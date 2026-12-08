"""Optional, display-only XYZ imagery for the embedded RViz."""

from dataclasses import dataclass
import math
import os
from queue import Empty, SimpleQueue
import re
from threading import Thread
import time
from urllib.parse import quote

from geometry_msgs.msg import PoseStamped
from PyQt5 import QtCore, QtGui, QtNetwork
import rospy

from .satellite_geometry import tile_window


TILE_PIXELS = 256
MAX_TILE_BYTES = 2 * 1024 * 1024
DOWNLOAD_TIMEOUT_MS = 8000
RETRY_SECONDS = 10


@dataclass(frozen=True)
class TileSource:
    template: str
    attribution: str
    zoom: int
    disk_cache: bool

    @classmethod
    def from_environment(cls):
        template = os.environ.get("SLICER_SATELLITE_URL", "").strip()
        attribution = os.environ.get("SLICER_SATELLITE_ATTRIBUTION", "").strip()
        key = os.environ.get("SLICER_SATELLITE_KEY", "")
        tokenized = "{key}" in template
        if not template or not attribution:
            raise ValueError("请配置卫星地图源和署名")
        if tokenized and not key:
            raise ValueError("卫星地图源缺少 API Key")
        try:
            zoom = int(os.environ.get("SLICER_SATELLITE_ZOOM", "18"))
        except ValueError:
            raise ValueError("卫星地图源缩放级别须为 16–20") from None
        if not 16 <= zoom <= 20 or any(token not in template for token in ("{z}", "{x}", "{y}")):
            raise ValueError("卫星地图源需要 XYZ 模板和 16–20 缩放级别")
        # Qt's disk cache stores request URLs, so keep tokenized URLs in memory.
        cache = os.environ.get("SLICER_SATELLITE_CACHE") == "1" and not tokenized
        if re.search(r"[{}]", re.sub(r"\{(?:z|x|y|key)\}", "", template)):
            raise ValueError("卫星地图源含有不支持的占位符")
        source = cls(template.replace("{key}", quote(key, safe="")), attribution, zoom, cache)
        url = source.url(0, 0)
        if not url.isValid() or url.scheme() not in ("http", "https") or not url.host() or url.userInfo():
            raise ValueError("卫星地图源需要 HTTP(S) URL")
        if tokenized and url.scheme() != "https":
            raise ValueError("使用 API Key 的卫星地图源需要 HTTPS")
        return source

    def url(self, x, y):
        return QtCore.QUrl(self.template.replace("{z}", str(self.zoom)).replace("{x}", str(x)).replace("{y}", str(y)))


def alignment_version(status, displayed_version=None):
    if (status is None or not status.transform_version or status.header.stamp.is_zero()
            or not 0 <= (rospy.Time.now() - status.header.stamp).to_sec() <= 1.0):
        return None
    if status.alignment_state == status.ALIGNMENT_READY and status.wgs84_valid:
        return status.transform_version
    if status.alignment_state == status.ALIGNMENT_DEGRADED and status.transform_version == displayed_version:
        return displayed_version
    return None


def project_samples(convert, center, version):
    x, y = center
    samples = []
    for px, py in ((x, y), (x + 20, y), (x, y + 20)):
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = rospy.Time.now()
        pose.pose.position.x, pose.pose.position.y = px, py
        pose.pose.orientation.w = 1.0
        answer = convert(pose)
        if not answer.success or answer.transform_version != version:
            raise ValueError("卫星地图坐标转换不可用")
        samples.append((px, py, answer.latitude_deg, answer.longitude_deg))
    return samples


def read_tile(data):
    buffer = QtCore.QBuffer()
    buffer.setData(data)
    buffer.open(QtCore.QIODevice.ReadOnly)
    reader = QtGui.QImageReader(buffer)
    size = reader.size()
    if not 0 < size.width() == size.height() <= 1024:
        return QtGui.QImage()
    return reader.read().scaled(TILE_PIXELS, TILE_PIXELS, transformMode=QtCore.Qt.SmoothTransformation)


class SatelliteBasemap(QtCore.QObject):
    def __init__(self, action, attribution, costmap, display, source):
        super().__init__(attribution)
        self.action, self.attribution, self.costmap, self.display = action, attribution, costmap, display
        self.source = source
        self.normal_alpha = costmap.subProp("Alpha").getValue()
        self.normal_palette = costmap.subProp("Color Scheme").getValue()
        self.version = None
        self.generation = 0
        self.projecting = self.visible = False
        self.retry_at = 0.0
        self.projected = SimpleQueue()
        self.replies = {}
        self.tiles = {}
        self.completed = None
        self.network = QtNetwork.QNetworkAccessManager(self)
        if source.disk_cache:
            cache = QtNetwork.QNetworkDiskCache(self.network)
            cache.setCacheDirectory(QtCore.QStandardPaths.writableLocation(
                QtCore.QStandardPaths.GenericCacheLocation) + "/slicer/satellite")
            cache.setMaximumCacheSize(32 * 1024 * 1024)
            self.network.setCache(cache)

        self.timeout = QtCore.QTimer(self, singleShot=True, interval=DOWNLOAD_TIMEOUT_MS)
        self.timeout.timeout.connect(self.download_failed)
        self.action.toggled.connect(self.toggle)
        self.action.setToolTip("配准后加载卫星底图")

    def toggle(self, checked):
        if not checked:
            self.reset()
            self.action.setToolTip("显示卫星底图")

    def reset(self):
        self.generation += 1
        self.version, self.completed = None, None
        self.retry_at = 0.0
        self.abort_download()
        if self.visible:
            self.render(QtGui.QImage(), [])
            self.costmap.subProp("Alpha").setValue(self.normal_alpha)
            self.costmap.subProp("Color Scheme").setValue(self.normal_palette)
            self.attribution.setVisible(False)
            self.visible = False

    def render(self, image, corners):
        try:
            coordinates = [coordinate for point in corners for coordinate in point]
            return QtCore.QMetaObject.invokeMethod(
                self.display, "setBasemap", QtCore.Qt.DirectConnection, QtCore.Q_RETURN_ARG(bool),
                QtCore.Q_ARG(QtGui.QImage, image), QtCore.Q_ARG("QVariantList", coordinates),
            )
        except RuntimeError:
            return False

    def update(self, status, convert):
        displayed_version = self.version if self.visible else None
        version = alignment_version(status, displayed_version) if self.action.isChecked() else None
        if self.version != version:
            self.reset()
            self.version = version
        try:
            generation, geometry = self.projected.get_nowait()
        except Empty:
            pass
        else:
            self.projecting = False
            if generation == self.generation:
                if geometry is None:
                    self.defer("坐标转换暂不可用，稍后重试")
                else:
                    self.start_download(*geometry)

        if self.completed is not None:
            image, corners = self.completed
            self.completed = None
            if self.render(image, corners):
                self.costmap.subProp("Color Scheme").setValue("costmap")
                self.costmap.subProp("Alpha").setValue(0.60)
                self.attribution.setVisible(True)
                self.visible = True
                self.action.setToolTip("隐藏卫星底图")
            else:
                self.defer("卫星底图渲染失败，稍后重试")

        if not self.action.isChecked():
            return
        if version is None:
            self.action.setToolTip("配准后加载卫星底图")
            return
        if self.visible or self.projecting or self.replies or time.monotonic() < self.retry_at:
            return
        if convert is None or not status.pose_valid or status.pose.header.frame_id != "map":
            return
        point = status.pose.pose.position
        if not all(map(math.isfinite, (point.x, point.y))):
            return
        self.projecting = True
        self.action.setToolTip("正在加载卫星底图")
        Thread(target=self.project, args=(convert, (point.x, point.y), version, self.generation), daemon=True).start()

    def project(self, convert, center, version, generation):
        try:
            geometry = tile_window(project_samples(convert, center, version), self.source.zoom)
        except (ValueError, OSError, rospy.ROSException, rospy.ServiceException):
            geometry = None
        self.projected.put((generation, geometry))

    def start_download(self, rows, corners):
        for row, tiles in enumerate(rows):
            for column, (x, y) in enumerate(tiles):
                request = QtNetwork.QNetworkRequest(self.source.url(x, y))
                request.setAttribute(QtNetwork.QNetworkRequest.CacheSaveControlAttribute, self.source.disk_cache)
                request.setAttribute(QtNetwork.QNetworkRequest.RedirectPolicyAttribute,
                                     QtNetwork.QNetworkRequest.NoLessSafeRedirectPolicy)
                request.setRawHeader(b"User-Agent", b"Slicer-Operator-UI/1.0")
                reply = self.network.get(request)
                self.replies[reply] = (column, row)
                reply.downloadProgress.connect(lambda size, _total, r=reply: self.check_size(r, size))
                reply.finished.connect(lambda r=reply: self.receive_tile(r, corners))
        self.timeout.start()

    def check_size(self, reply, size):
        if reply in self.replies and size > MAX_TILE_BYTES:
            self.download_failed()

    def receive_tile(self, reply, corners):
        location = self.replies.pop(reply, None)
        reply.deleteLater()
        if location is None:
            return
        if reply.error() != QtNetwork.QNetworkReply.NoError or reply.bytesAvailable() > MAX_TILE_BYTES:
            self.download_failed()
            return
        image = read_tile(reply.readAll())
        if image.isNull():
            self.download_failed()
            return
        self.tiles[location] = image
        if self.replies:
            return
        self.timeout.stop()
        mosaic = QtGui.QImage(3 * TILE_PIXELS, 3 * TILE_PIXELS, QtGui.QImage.Format_RGB32)
        mosaic.fill(QtCore.Qt.white)
        painter = QtGui.QPainter(mosaic)
        for (column, row), tile in self.tiles.items():
            painter.drawImage(column * TILE_PIXELS, row * TILE_PIXELS, tile)
        painter.end()
        self.tiles.clear()
        self.completed = mosaic, corners

    def abort_download(self):
        self.timeout.stop()
        replies, self.replies = self.replies, {}
        self.tiles.clear()
        for reply in replies:
            reply.abort()

    def defer(self, text):
        self.retry_at = time.monotonic() + RETRY_SECONDS
        self.action.setToolTip(text)

    def download_failed(self):
        self.abort_download()
        self.defer("卫星底图下载失败，稍后重试")

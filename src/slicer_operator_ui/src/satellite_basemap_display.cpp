#include <OgreException.h>
#include <OgreManualObject.h>
#include <OgreMaterialManager.h>
#include <OgreSceneManager.h>
#include <OgreSceneNode.h>
#include <OgreTechnique.h>
#include <OgreTextureManager.h>
#include <QImage>
#include <QVariant>
#include <cmath>
#include <pluginlib/class_list_macros.h>
#include <rviz/display.h>

namespace slicer_operator_ui
{
class SatelliteBasemapDisplay : public rviz::Display
{
  Q_OBJECT

public:
  ~SatelliteBasemapDisplay() override
  {
    clearImage();
    if (quad_)
      scene_manager_->destroyManualObject(quad_);
    if (!material_.isNull())
      Ogre::MaterialManager::getSingleton().remove(material_->getHandle());
  }

public Q_SLOTS:
  // Coordinates are in map metres, clockwise from the image's top left.
  bool setBasemap(const QImage& image, const QVariantList& corners)
  {
    clearImage();
    queueRender();
    if (image.isNull())
      return true;
    if (!isEnabled() || fixed_frame_ != "map" || corners.size() != 8 ||
        image.width() > 4096 || image.height() > 4096)
      return false;

    Ogre::Real xy[8];
    for (int index = 0; index < corners.size(); ++index)
    {
      bool valid;
      xy[index] = corners[index].toDouble(&valid);
      if (!valid || !std::isfinite(xy[index]))
        return false;
    }

    try
    {
      if (!quad_)
        initializeQuad();

      const auto pixels = image.convertToFormat(QImage::Format_RGBA8888);
      if (pixels.isNull())
        return false;
      Ogre::DataStreamPtr data(new Ogre::MemoryDataStream(
          const_cast<uchar*>(pixels.constBits()), pixels.sizeInBytes()));
      texture_ = Ogre::TextureManager::getSingleton().loadRawData(
          material_->getName() + "Texture", Ogre::ResourceGroupManager::DEFAULT_RESOURCE_GROUP_NAME,
          data, pixels.width(), pixels.height(), Ogre::PF_BYTE_RGBA, Ogre::TEX_TYPE_2D, 0);
      auto* sampler = material_->getTechnique(0)->getPass(0)->getTextureUnitState(0);
      sampler->setTextureName(texture_->getName());

      constexpr float uv[][2] = {{0, 0}, {1, 0}, {1, 1}, {0, 1}};
      quad_->begin(material_->getName(), Ogre::RenderOperation::OT_TRIANGLE_LIST);
      for (int index = 0; index < 4; ++index)
      {
        quad_->position(xy[2 * index], xy[2 * index + 1], 0);
        quad_->textureCoord(uv[index][0], uv[index][1]);
      }
      quad_->quad(0, 1, 2, 3);
      quad_->end();
      quad_->setVisible(true);
    }
    catch (const Ogre::Exception&)
    {
      clearImage();
      return false;
    }
    return true;
  }

protected:
  void onDisable() override
  {
    clearImage();
  }

  void fixedFrameChanged() override
  {
    clearImage();
  }

private:
  void initializeQuad()
  {
    static unsigned int display_count = 0;
    auto& materials = Ogre::MaterialManager::getSingleton();
    material_ = materials.create("SlicerSatelliteBasemap" + std::to_string(++display_count),
                                 Ogre::ResourceGroupManager::DEFAULT_RESOURCE_GROUP_NAME);
    material_->setLightingEnabled(false);
    material_->setDepthCheckEnabled(false);
    material_->setDepthWriteEnabled(false);
    material_->setCullingMode(Ogre::CULL_NONE);
    auto* sampler = material_->getTechnique(0)->getPass(0)->createTextureUnitState();
    sampler->setTextureAddressingMode(Ogre::TextureUnitState::TAM_CLAMP);

    quad_ = scene_manager_->createManualObject();
    // RViz Map with Draw Behind uses queue 4. Do not write the depth buffer.
    quad_->setRenderQueueGroup(Ogre::RENDER_QUEUE_3);
    scene_node_->attachObject(quad_);
  }

  void clearImage()
  {
    if (quad_)
      quad_->setVisible(false);
    if (!texture_.isNull())
    {
      material_->getTechnique(0)->getPass(0)->getTextureUnitState(0)->setTextureName("");
      Ogre::TextureManager::getSingleton().remove(texture_->getHandle());
      texture_.setNull();
    }
    if (quad_)
      quad_->clear();
  }

  Ogre::ManualObject* quad_ = nullptr;
  Ogre::MaterialPtr material_;
  Ogre::TexturePtr texture_;
};
}  // namespace slicer_operator_ui

PLUGINLIB_EXPORT_CLASS(slicer_operator_ui::SatelliteBasemapDisplay, rviz::Display)

#include "satellite_basemap_display.moc"

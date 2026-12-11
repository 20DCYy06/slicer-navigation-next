"""Replay appearance, occlusion and departure of a panel into the same native scan mapper."""
import argparse
import json
from pathlib import Path
import subprocess


def main(out):
    out.mkdir(parents=True, exist_ok=True)
    binary = Path(__file__).parent.resolve()/'build/mapping_replay'
    samples = ''
    states = []
    probes = {'panel': (1.025,.025), 'side_wall': (2.025,1.025), 'rear': (-.975,.025)}
    # A stationary offset side wall remains outside the central ray.
    for name, frames, expected in [
        ('observed', ['.025 .025 2\n1.025 .025\n2.025 1.025\n']*5, 'occupied'),
        ('no_valid_beam', ['.025 .025 0\n']*8, 'occupied'),
        ('observed_clear', ['.025 .025 1\n3.025 .025\n']*18, 'free'),
    ]:
        samples += ''.join(frames)
        file = out/(name + '.ot')
        subprocess.run([binary, file], input=samples, text=True, check=True, stdout=subprocess.DEVNULL)
        state = {key: subprocess.check_output([binary,'--probe',file,str(x),str(y)],
                     text=True).strip() for key,(x,y) in probes.items()}
        assert state == dict(panel=expected, side_wall='occupied', rear='unknown'), state
        states.append(dict(stage=name, **state))
    (out/'states.json').write_text(json.dumps(states, indent=2) + '\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out',type=Path)
    main(parser.parse_args().out)

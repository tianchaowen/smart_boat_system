"""Compile and run the sketch's command and safety logic without a board."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('arduino_json', type=Path, help='ArduinoJson 7.4.2 library root')
    parser.add_argument('--compiler', nargs='+', default=['c++'])
    args = parser.parse_args()
    tests = Path(__file__).resolve().parent
    sketch = tests.parent / 'firmware' / 'ship_mcu_controller_v31_dip'
    source = (sketch / (sketch.name + '.ino')).read_text(encoding='utf8')
    with tempfile.TemporaryDirectory() as directory:
        work = Path(directory)
        # Top-level definitions end at column zero. Only the HAL and state are mocked.
        with (work / 'extracted.h').open('w', encoding='utf8') as header:
            for name in ('setMotorOutput', 'disarmMotor', 'triggerEstop',
                         'checkLinkWatchdog', 'handleCommand'):
                start = source.rindex('void ' + name + '(')
                end = source.index('\n}', start) + 2
                print(source[start:end], file=header)
        for name in ('v31_logic', 'v31_safety'):
            binary = work / (name + ('.exe' if os.name == 'nt' else ''))
            subprocess.run([*args.compiler, '-std=c++17', '-I', str(args.arduino_json / 'src'),
                            '-I', str(sketch), '-I', str(work), str(tests / (name + '.cpp')),
                            '-o', str(binary)], check=True)
            subprocess.run([str(binary)], check=True)
            print(name, 'passed')


if __name__ == '__main__':
    main()

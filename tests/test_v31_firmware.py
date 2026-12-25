"""Compare the published carrier netlist with the V3.1 sketch."""
import csv
import json
import re
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SKETCH = ROOT / 'firmware/ship_mcu_controller_v31_dip'


class CarrierTest(unittest.TestCase):
    def test_pinout(self):
        with (ROOT / 'hardware/esp32_carrier_pcb_v31_dip/Pinout.csv').open(
                encoding='utf-8-sig', newline='') as f:
            nets = {(r[0], r[1]): r[2] for r in csv.reader(f) if r}
        closeout = ROOT / 'hardware/esp32_carrier_pcb_v31_dip/Closeout_UNVERIFIED'
        maps = []
        for kind in ('PCB', 'Schematic'):
            data = json.loads((closeout / f'{kind}_Netlist_Closeout.enet').read_bytes())
            maps.append({(c['props']['Designator'], pin): info['net']
                         for c in data['components'].values()
                         for pin, info in c['pinInfoMap'].items()})
        self.assertEqual(maps[0], maps[1])
        selected = maps[0]
        self.assertEqual(len(selected), 206)
        self.assertEqual([selected['J_EC11', p] for p in '34'], ['EC11_A', 'EC11_B'])
        self.assertEqual([selected['J_MENC', p] for p in '34'], ['ENC_A', 'ENC_B'])
        self.assertEqual([selected[r, p] for r in ('R1', 'R2') for p in '12'],
                         ['VBAT_PROT', 'VOLT_ADC', 'VOLT_ADC', 'GND'])
        source = (SKETCH / (SKETCH.name + '.ino')).read_text(encoding='utf8')
        source += (SKETCH / 'v31.h').read_text(encoding='utf8')
        pins = dict(re.findall(r'int PIN_(\w+)\s*=\s*(\d+);', source))
        # N16R8 dual USB board, pin 1 at antenna end
        rows = {'L': {4:4, 5:5, 6:6, 7:7, 8:15, 9:16, 10:17, 11:18,
                      12:8, 15:9, 16:10, 17:11, 20:14},
                'R': {4:1, 5:2, 6:42, 7:41, 8:40, 9:39, 10:38, 18:21}}
        by_gpio = {gpio: nets['U_S3_' + side, str(pin)]
                   for side, row in rows.items() for pin, gpio in row.items()}
        actual = {gpio: selected['U_S3_' + side, str(pin)]
                  for side, row in rows.items() for pin, gpio in row.items()}
        self.assertEqual(len(pins), 21)
        aliases = {'DS18B20':'TEMP_DQ', 'DRV_SLEEP':'DRV_SLP_MCU',
                   'ENCODER_A':'ENC_A', 'ENCODER_B':'ENC_B', 'BUZZER':'BUZZER_CTRL'}
        self.assertEqual(sorted(map(int, pins.values())), sorted(by_gpio))
        for name, gpio in pins.items():
            net = aliases.get(name, name + '_3V' if name.startswith('LCD_') else name)
            self.assertEqual(actual[int(gpio)], net, name)
            self.assertEqual(by_gpio[int(gpio)], 'NC' if name.startswith('EC11_')
                             else '/' + net, name)
        for ref in ('J_EC11', 'J_MENC'):
            self.assertEqual([nets[ref, p] for p in '34'], ['/ENC_A', '/ENC_B'])
        self.assertEqual([nets[r, p] for r in ('R1', 'R2') for p in '12'],
                         ['/VBAT_PROT', '/VOLT_ADC', '/VOLT_ADC', '/GND'])

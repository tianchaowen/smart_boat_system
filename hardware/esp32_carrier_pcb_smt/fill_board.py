"""Run with KiCad 9's bundled Python after generate_pcb_smt.py."""
from pathlib import Path
import pcbnew

folder = Path(__file__).resolve().parent
path = folder / "smart_boat_esp32_smt.kicad_pcb"
board = pcbnew.LoadBoard(str(path))
lib = folder / "BoatV3.pretty"
lib.mkdir(exist_ok=True)
writer = pcbnew.PCB_IO_KICAD_SEXPR()
saved = set()
for part in board.GetFootprints():
    name = part.GetFPIDAsString()
    if name not in saved:
        writer.FootprintSave(str(lib), part.Duplicate())
        saved.add(name)
pcbnew.ZONE_FILLER(board).Fill(board.Zones())
if not pcbnew.SaveBoard(str(path), board):
    raise RuntimeError("KiCad board save failed")
print(len(saved), "local footprints saved, ground planes filled.")


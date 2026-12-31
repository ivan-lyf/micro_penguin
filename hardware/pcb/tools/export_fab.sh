#!/bin/sh
# Rebuilds everything in ../fab from the KiCad files. Needs KiCad 9 on the PATH. Run it from the tools folder.
set -e
cd "$(dirname "$0")/.."
B=penguin_body; T=$(mktemp -d)
kicad-cli sch erc --severity-all --exit-code-violations -o "$T/erc.rpt" $B.kicad_sch
kicad-cli pcb drc --severity-error --schematic-parity --exit-code-violations -o "$T/drc.rpt" $B.kicad_pcb
mkdir -p fab "$T/g"
kicad-cli pcb export gerbers --no-protel-ext -l F.Cu,In1.Cu,In2.Cu,B.Cu,F.Mask,B.Mask,F.SilkS,B.SilkS,F.Paste,Edge.Cuts -o "$T/g/" $B.kicad_pcb
kicad-cli pcb export drill --excellon-units mm --excellon-separate-th -o "$T/g/" $B.kicad_pcb
kicad-cli sch export pdf -o fab/schematic.pdf $B.kicad_sch
kicad-cli pcb export pdf --black-and-white --exclude-value -l F.Mask,F.SilkS,Edge.Cuts -o fab/paper_fit_check.pdf $B.kicad_pcb
kicad-cli pcb export step --force --board-only -o fab/penguin_body_outline.step $B.kicad_pcb
rm -f fab/penguin_body_revA_gerbers.zip
python3 -c "import zipfile,glob,os,sys; z=zipfile.ZipFile('fab/penguin_body_revA_gerbers.zip','w',zipfile.ZIP_DEFLATED); [z.write(f,os.path.basename(f)) for f in sorted(glob.glob(sys.argv[1]+'/*'))]" "$T/g"

# Validation of KinetusLab against MATLAB

- `report/validation_report.pdf`: the report
- `matlab/`: the MATLAB scripts, one per case (`run_all` runs them all)
- `data/`: the KinetusLab results they compare with
- `models/`: the drawn models (`.kinetus`, open them in KinetusLab) and their MuJoCo XML
- `results/results.mat`: everything `run_all` computed

Repeat it: `cargo run --release --example validation -- validation` in `mujoco_lab_rs`, `run_all` in MATLAB, then
`pdflatex validation_report` twice in `report`. The first step can be skipped: the KinetusLab results are included.

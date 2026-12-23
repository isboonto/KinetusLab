KinetusLab validation: MATLAB scripts

    run_all        runs every case, prints the tables, writes ../results and ../report

Each caseNN_*.m can also run on its own. The scripts read the KinetusLab results from ../data.
Needed: MATLAB and the Control System Toolbox. derive_equations also needs the Symbolic Math Toolbox
(it checks the equations of motion; the other scripts run without it). Written and run with R2026b.

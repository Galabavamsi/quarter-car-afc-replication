# paper_v3: two-column paper and improvement studies

- `QuarterCar_AFC_Paper.pdf` / `.tex`: the IEEE-style two-column paper (13 pages). Build with `pdflatex` twice.
- `make_paper_figures.m`, `make_improvement_figures.m`: regenerate every figure in `figs/` (run from MATLAB; they read `../results/` and `results/`).
- `run_improvements.m`: the new studies, one per `part` (1 stabilised AFC-SD, 2 AFC-AW theory checks, 3 tuned comparators, 4 200-plant Monte Carlo (about 8 min), 5 comfort trade-off, 6 identifiability map). Text summaries and `.mat` files go to `results/`.
- The sampled-data projection (AFC-AW-P) is an optional `C.proj` field in `afc2/qc_controller.m`; existing results are unchanged when it is absent.

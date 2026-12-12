# Changes for the Overleaf copy

If nobody has edited the Overleaf project, upload `SA_AFC_TVT_overleaf.zip` as a new project and ignore this folder.
If the Overleaf copy has been edited, make these nine changes there instead, so no edits are lost.

1. **Upload** `fig_ml.pdf` into the `figs/` folder.
2. **Append** the contents of `new_refs.bib` to the end of `refs.bib`.
3. **Paste** the contents of `new_section.tex` immediately before the line `\section{Discussion}\label{sec:disc}`.
4. **Title**: replace the ending `With Relaxed Prescribed Performance` by `With Gaussian-Process Gain Tuning`.
5. **Abstract**: add this sentence at the end, before `\end{abstract}`:

```
Finally, the controller is shown to run on three sensors with almost no loss, and a Gaussian-process Bayesian optimisation tunes three of its gains on the rig in 40 closed-loop trials under a gain-margin test: over 12 rigs with different valve parameters it lowers the harmonic-road IAE by 22\% on average and lowers the inner gain on the five rigs where the model-based value lacks margin.
```

6. **Keywords**: after `sampled-data control,` add `output feedback, Bayesian optimisation,`.
7. **Contributions** (Section I-B): add this item before the item `Comprehensive evaluation`:

```
\item \textbf{Output feedback and data-driven gain tuning.} The controller is run from three sensors through a high-gain observer or an extended Kalman filter, and its three gain scales are tuned on the rig by Gaussian-process Bayesian optimisation subject to a gain-margin test, which removes the dependence of the inner gain on the poorly identified valve model.
```

   and replace the sentence `No neural network or online approximator is used; ...` by:

```
No neural network or online approximator enters the control law; the additions to it are a scalar state, a scalar gain and a projection step, and the learning component is an offline Gaussian-process surrogate that only selects three gains.
```

   and in the paragraph `The paper is organised as follows`, after `Section~\ref{sec:results} reports the simulations,` add `Section~\ref{sec:ml} treats output feedback and data-driven tuning,`.
8. **Discussion, Limitations**: before the sentence starting `Hardware-in-the-loop and rig experiments`, add:

```
The tuning of Section~\ref{sec:ml} is constrained but not safe during exploration: on average 16 of the 40 trials violated the gain-margin test before the search settled, so on hardware the test must be run at reduced amplitude or with a safe-exploration scheme \cite{berkenkamp2023}; the rigs are simulated and the calibration roads are few.
```

9. **Conclusion**: add at the end:

```
The controller runs on three sensors with almost no loss, and Gaussian-process tuning of three gain scales on the rig under a gain-margin test lowers the harmonic IAE by 22\% on average over 12 rigs while correcting the inner gain on the rigs where the model-based value lacks margin.
```

# References

Papers this controller is based on or compared against. The PDFs are not
stored in the repository; download them from arXiv (keep local copies in the
git-ignored `refs/` folder if you like).

| paper | arXiv | used for |
|-------|-------|----------|
| K. Inami, S. Sakaino, T. Tsuji, *Motion ReTouch: Motion Modification Using Four-Channel Bilateral Control* | [2502.20982](https://arxiv.org/abs/2502.20982) | source of the dynamics model (eqs. 7, 9) and the Table I parameters in `config/arm*.json` |
| Y. Saigusa, S. Sakaino, T. Tsuji, *Imitation Learning for Nonprehensile Manipulation through Self-Supervised Learning Considering Motion Speed* | [2206.10289](https://arxiv.org/abs/2206.10289) | controller structure (position PD + force P + DOB/RFOB), per-joint gains (Table 1), identified J/D/gravity (Table 2) |
| K. Yamane, Y. Saigusa, S. Sakaino, T. Tsuji, *Soft and Rigid Object Grasping With Cross-Structure Hand Using Bilateral Control-Based Imitation Learning* | [2311.09555](https://arxiv.org/abs/2311.09555) | 4-channel bilateral control and the DOB/RFOB equations (1)-(7) |
| K. Yamane et al., *Fast Bilateral Teleoperation and Imitation Learning Using Sensorless Force Control via Accurate Dynamics Model* | [2507.06174](https://arxiv.org/abs/2507.06174) | newer approach: full M(theta) model, velocity and external-force observers |
| J. Oaki, K. Yamane, K. Inami, S. Sakaino, *A Reproducible and Physically Feasible Dynamic Parameter Identification Framework for a Low-Cost Robot Arm* | [2605.15949](https://arxiv.org/abs/2605.15949) | CRANE-X7 parameter identification, measured torque constants, I/O delay |

`dob_test_unified.cpp` in this folder is the original single-file prototype
the controller was ported from.

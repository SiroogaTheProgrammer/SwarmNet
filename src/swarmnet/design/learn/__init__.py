"""Learning from the design solvers: data, surrogates and generators for synthesis.

The physics stays the judge. Networks here only propose designs and speed the search up;
whatever they suggest is evaluated, optimised and certified by the real solvers
(``synth.evaluate``, ``synth.optimize``) before anyone sees it.

- ``dataset``: random missions and random designs through ``synth.evaluate`` (step 1), and
  synthesised optima of random missions (the generator's data).
- ``nets``: a small multilayer perceptron, inference in the standard library; weights are
  trained offline (``tools/train_design_nets.py``, numpy) and committed as JSON, like the
  small-UAV classifier.
- ``surrogate``: predicts every constraint and the objective of a design in microseconds;
  synthesis uses it to pick its starting points and to rank airfoils (``synth --surrogate``).
- ``generator``: mission -> the optimal design of each family, in one step.

Standard library only, like the rest of ``design``.
"""

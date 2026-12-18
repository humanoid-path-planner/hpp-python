# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/).

## [Unreleased]
- [core] In pathValidation, raise and exception if wrapper wraps no object. - #213
- [core] Bind PathValidation.setSecurityMarginBetweenBodies - note that PathValidation is dynamic cast into hpp::core::ObstacleUserInterface.
- [core] Bind class configurationShooter::Gaussian.
- [manipulation] Problem.pathValidation also sets the edge-validation factory
- [problem_file] Build a planning problem from a problem file (TOML)
- [problem_file] Validate configurations for collision by default
- [core] Problem.addConfigValidation raises on an unknown type
- [CMake] Set the install RPATH of the bindings, for relocatable installs (pip wheels)
- [pyproject] Add pyproject.toml with the package metadata (description, authors, maintainers, project URLs)
- [CI] Upload the pyhpp package with its stubs
- [core] Fix the base class of CollisionPathValidationReport: reports of discretized path validations can be read
- [manipulation] Bind Transition.targetConstraint
- [constraints] Bind BySubstitution.getRightHandSide
- [manipulation] Graph.generateTargetConfig raises on a configuration of wrong size
- [tools] Add explain_target, to explain why generateTargetConfig fails

## [9.2.0] - 2026-10-29

- [ConstraintGraphFactory] Register equivalent transitions
- [manipulation] Bind equivalent transition
- [manipulation] Remove class ManipulationSpline
- [path-validation] Create NoValidation without a ProblemSolver

## [9.1.0] - 2026-10-13

- [README] Rewrite
- [CI] Generate the Python API reference
- [doc] Keep underscores of method names in API tables
- [manipulation] Bind ManipulationSpline from C++
- [manipulation] Add spline smoothing by transition and state
- [Problem] Fix constraint handling and projection defaults
- [core] Expose sparse spline constraint and cost matrices as dense matrices
- [pinocchio.Gripper] change name from getter to property
- Expose Progressive::timeOut() to Python
- Fix combinatorial blowup in ConstraintGraphFactory._recurse() from missing negative-memoization

## [9.0.2] - 2026-07-24



## [9.0.1] - 2026-07-13



## [9.0.0] - 2026-07-13



## [7.0.0] - 2026-03-06



## [6.1.0] - 2025-10-24



## [6.0.0] - 2024-12-20

Initial release

[Unreleased]: https://github.com/humanoid-path-planner/hpp-python/compare/v9.2.0...HEAD
[9.2.0]: https://github.com/humanoid-path-planner/hpp-python/compare/v9.1.0...v9.2.0
[9.1.0]: https://github.com/humanoid-path-planner/hpp-python/compare/v9.0.2...v9.1.0
[9.0.2]: https://github.com/humanoid-path-planner/hpp-python/compare/v9.0.1...v9.0.2
[9.0.1]: https://github.com/humanoid-path-planner/hpp-python/compare/v9.0.0...v9.0.1
[9.0.0]: https://github.com/humanoid-path-planner/hpp-python/compare/v7.0.0...v9.0.0
[7.0.0]: https://github.com/humanoid-path-planner/hpp-python/compare/v6.1.0...v7.0.0
[6.1.0]: https://github.com/humanoid-path-planner/hpp-python/compare/v6.0.0...v6.1.0
[6.0.0]: https://github.com/humanoid-path-planner/hpp-python/releases/tag/v6.0.0

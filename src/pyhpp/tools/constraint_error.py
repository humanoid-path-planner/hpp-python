import numpy as np

from pyhpp.core import ConfigProjector


def describe_error(config_projector, q):
    """Compute constraint errors and map each component to its constraint.

    Args:
        config_projector: A ConfigProjector instance.
        q: Configuration vector to check.

    Returns:
        Tuple of (entries, satisfied) where entries is a list of dicts with:
            name: constraint function name
            error: numpy array of error values
            norm: L2 norm of the error
            kind: "implicit" or "explicit"
            priority: priority level (implicit) or None (explicit)
            satisfied: whether norm < threshold
    """
    solver = config_projector.solver()
    threshold = config_projector.errorThreshold()

    raw, satisfied = solver.describeError(q)

    entries = []
    for name, error, kind, priority in raw:
        error = np.array(error)
        norm = float(np.linalg.norm(error))
        entries.append(
            {
                "name": name,
                "error": error,
                "norm": norm,
                "kind": kind,
                "priority": priority if priority >= 0 else None,
                "satisfied": norm < threshold,
            }
        )

    return entries, satisfied


def print_error(config_projector, q):
    """Print a human-readable breakdown of constraint errors."""
    entries, satisfied = describe_error(config_projector, q)
    threshold = config_projector.errorThreshold()

    print(f"Overall satisfied: {satisfied}  (threshold: {threshold:.0e})")
    print(f"{'Constraint':<50} {'Kind':<10} {'Pri':<5} {'Norm':>12} {'OK?':>5}")
    print("-" * 85)
    for e in entries:
        pri = str(e["priority"]) if e["priority"] is not None else "-"
        ok = "yes" if e["satisfied"] else "NO"
        print(f"{e['name']:<50} {e['kind']:<10} {pri:<5} {e['norm']:>12.6e} {ok:>5}")


def explain_target(graph, transition, q_rhs, q_start, shooter):
    """Explain why graph.generateTargetConfig(transition, q_rhs, q_start) fails.

    Returns None if it succeeds, otherwise a message: the (waypoint) transition
    that fails, how many random starts succeed instead and the joints stopped on
    a bound, or the constraints that cannot be satisfied together::

        success, q, _ = graph.generateTargetConfig(transition, q_rhs, q_start)
        if not success:
            print(explain_target(graph, transition, q_rhs, q_start, shooter))

    Level-set transitions always fail while the roadmap is empty, whatever the
    message says.
    """
    steps = [transition]
    if transition.isWaypointTransition():
        steps = [transition.waypoint(i) for i in range(transition.nbWaypoints() + 1)]
    for step in steps:
        success, q, _ = graph.generateTargetConfig(step, q_rhs, q_start)
        if not success:
            break
        q_rhs = q
    else:
        return None
    projector = step.targetConstraint().configProjector()
    projector.setRightHandSideFromConfig(q_rhs)
    starts = [shooter.shoot() for _ in range(100)]
    n = sum(projector.apply(s.copy()) for s in starts)
    msg = f"{step.name()}: {n}/{len(starts)} random starts succeed"
    if n == 0:
        conflict = _conflicting_constraints(projector, graph.robot, q_rhs, starts)
        if not conflict:
            return f"{msg}\nmore iterations or a larger error threshold needed"
        msg += "\nconstraints that cannot be satisfied together:"
        for c in conflict:
            rhs = projector.solver().getRightHandSide(c).round(4).tolist()
            msg += f"\n  {c.function().name()}, right hand side: {rhs}"
        return msg
    model = graph.robot.model()
    # A joint locked on its bound is there in q_rhs too.
    on_bound = (q <= model.lowerPositionLimit) | (q >= model.upperPositionLimit)
    on_bound &= q != q_rhs
    joints = [
        model.names[j]
        for j in range(1, model.njoints)
        if on_bound[model.idx_qs[j] : model.idx_qs[j] + model.nqs[j]].any()
    ]
    return f"{msg}\njoints on a bound: {', '.join(joints) or 'none'}"


def _conflicting_constraints(projector, robot, q_rhs, starts):
    """Leave out each constraint in turn if the others still fail from all starts."""

    def feasible(constraints):
        # The solver stops on steps below 1e-6: it may not reach a smaller error.
        threshold = max(projector.errorThreshold(), 1e-5)
        cp = ConfigProjector(robot, "", threshold, 10 * projector.maxIterations())
        for c in constraints:
            cp.add(c, 0)
        cp.setRightHandSideFromConfig(q_rhs)
        return any(cp.apply(s.copy()) for s in starts)

    constraints = list(projector.numericalConstraints())
    if feasible(constraints):
        return []
    for c in list(constraints):
        rest = [d for d in constraints if d is not c]
        if not feasible(rest):
            constraints = rest
    return constraints

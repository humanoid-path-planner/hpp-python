//
// Copyright (c) 2025, CNRS
// Authors: Florent Lamiraux, Paul Sardin
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:

// 1. Redistributions of source code must retain the above copyright
// notice, this list of conditions and the following disclaimer.

// 2. Redistributions in binary form must reproduce the above
// copyright notice, this list of conditions and the following
// disclaimer in the documentation and/or other materials provided
// with the distribution.

// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
// "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
// LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
// FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
// COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT,
// INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
// (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
// SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
// HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT,
// STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED
// OF THE POSSIBILITY OF SUCH DAMAGE.

#include <../src/pyhpp/manipulation/device.hh>
#include <../src/pyhpp/manipulation/graph.hh>
#include <../src/pyhpp/manipulation/problem.hh>
#include <boost/operators.hpp>
#include <boost/python.hpp>
#include <hpp/constraints/convex-shape-contact.hh>
#include <hpp/constraints/differentiable-function.hh>
#include <hpp/constraints/explicit/convex-shape-contact.hh>
#include <hpp/core/roadmap.hh>
#include <hpp/manipulation/graph/edge.hh>
#include <hpp/manipulation/graph/graph.hh>
#include <hpp/manipulation/graph/guided-state-selector.hh>
#include <hpp/manipulation/graph/state-selector.hh>
#include <hpp/manipulation/graph/state.hh>
#include <hpp/manipulation/steering-method/graph.hh>
#include <pinocchio/spatial/se3.hpp>

#include "hpp/manipulation/constraint-set.hh"
#include "pyhpp/core/path-validation.hh"
#include "pyhpp/core/problem.hh"

// DocNamespace(hpp::manipulation::graph)

namespace {

const char* DOC_CREATESTATE =
    "Create one or several states. "
    "The order is important - the first should be the most restrictive one as "
    "a configuration "
    "will be in the first state for which the constraints are satisfied.";

const char* DOC_CREATETRANSITION =
    "Create a transition. "
    "The weights define the probability of selecting a transition among all "
    "the "
    "outgoing transitions of a state. The probability of a transition is "
    "w_i / sum(w_j), where each w_j corresponds to an outgoing transition from "
    "a given state. "
    "To have a transition that cannot be selected by the M-RRT algorithm but "
    "is still "
    "acceptable, set its weight to zero.";

const char* DOC_SETCONTAININGNODE =
    "Set in which state a transition is. "
    "Paths satisfying the transition constraints satisfy the state "
    "constraints.";

const char* DOC_GETCONTAININGNODE =
    "Get the name of the state in which a transition is. "
    "Paths satisfying the transition constraints satisfy the state "
    "constraints.";

const char* DOC_SETSHORT =
    "Set that a transition is short. "
    "When a transition is tagged as short, extension along this transition is "
    "done differently in RRT-like algorithms. Instead of projecting "
    "a random configuration in the destination state, the "
    "configuration to extend itself is projected in the destination "
    "state. This makes the rate of success higher.";

const char* DOC_ISSHORT = "Check if a transition is short.";

const char* DOC_CREATEWAYPOINTTRANSITION =
    "Create a WaypointTransition. "
    "See documentation of class hpp::manipulation::graph::WaypointEdge "
    "for more information.";

const char* DOC_CREATELEVELSETTRANSITION =
    "Create a LevelSetTransition. "
    "See documentation of class hpp::manipulation::graph::LevelSetEdge "
    "for more information.";

const char* DOC_GETNODESCONNECTEDBYTRANSITION =
    "Get the names of the states connected by a transition.";

const char* DOC_GETWEIGHT = "Get weight of a transition.";

const char* DOC_SETWEIGHT =
    "Set weight of a transition. "
    "You cannot set weight for waypoint transitions.";

const char* DOC_GETSTATE =
    "Get the name of the state corresponding to the configuration.";

const char* DOC_ADDNUMERICALCONSTRAINT =
    "Add a numerical constraint to a state.";

const char* DOC_ADDNUMERICALCONSTRAINTSTOSTATE =
    "Add numerical constraints to a state.";

const char* DOC_ADDNUMERICALCONSTRAINTSTOTRANSITION =
    "Add numerical constraints to a TRANSITION.";

const char* DOC_ADDNUMERICALCONSTRAINTSFORPATH =
    "Add numerical constraints for path to a state.";

const char* DOC_GETNUMERICALCONSTRAINTSFORSTATE =
    "Get numerical constraints of a state.";
const char* DOC_GETNUMERICALCONSTRAINTSFOREDGE =
    "Get numerical constraints of an edge.";
const char* DOC_GETNUMERICALCONSTRAINTSFORGRAPH =
    "Get numerical constraints of the graph.";

const char* DOC_RESETCONSTRAINTS = "Reset constraints of a state.";

const char* DOC_REGISTERCONSTRAINTS = "Register constraints in the graph.";

const char* DOC_GETCONFIGERRORFORSTATE =
    "Get error of a config with respect to a state constraint. "
    "Returns whether the configuration belongs to the state. "
    "Calls core::ConstraintSet::isSatisfied for the state constraints.";

const char* DOC_GETCONFIGERRORFORTRANSITION =
    "Get error of a config with respect to a transition constraint. "
    "Returns whether the configuration belongs to the transition. "
    "Calls core::ConfigProjector::rightHandSideFromConfig with "
    "the input configuration and then core::ConstraintSet::isSatisfied "
    "on the transition constraints.";

const char* DOC_GETCONFIGERRORFORTRANSITIONLEAF =
    "Get error of a config with respect to a transition foliation leaf. "
    "Returns whether config can be the end point of a path of the transition "
    "starting at leafConfig.";

const char* DOC_GETCONFIGERRORFORTRANSITIONTARGET =
    "Get error of a config with respect to the target of a transition "
    "foliation leaf. "
    "Returns whether config can be the end point of a path of the transition "
    "starting at leafConfig.";

const char* DOC_APPLYSTATECONSTRAINTS =
    "Apply constraints to a configuration. "
    "Returns tuple with success flag, output configuration, and "
    "error norm.";

const char* DOC_APPLYLEAFCONSTRAINTS =
    "Apply transition constraints to a configuration. "
    "Returns tuple with success flag, output configuration, and "
    "error norm. "
    "If success, the output configuration is reachable from q_rhs along the "
    "transition.";

const char* DOC_GENERATETARGETCONFIG =
    "Generate configuration in destination state on a given leaf. "
    "Returns tuple with success flag, output configuration, and "
    "error norm. "
    "Computes a configuration in the destination state of the transition, "
    "reachable from q_rhs.";

const char* DOC_ADDLEVELSETFOLIATION =
    "Add the numerical constraints to a LevelSetTransition that create the "
    "foliation.";

const char* DOC_GETSECURITYMARGINMATRIXFORTRANSITION =
    "Get security margin matrix for a transition as list of lists.";

const char* DOC_SETSECURITYMARGINFORTRANSITION =
    "Set collision security margin for a pair of joints along a transition.";

const char* DOC_GETRELATIVEMOTIONMATRIX =
    "Get relative motion matrix for a transition as list of lists.";

const char* DOC_REMOVECOLLISIONPAIRFROMTRANSITION =
    "Remove collision pairs from a transition.";

const char* DOC_CREATESUBGRAPH =
    "Create a subgraph with guided state selection.";

const char* DOC_SETTARGETNODELIST =
    "Set the target state list for guided state selection.";

const char* DOC_DISPLAYSTATECONSTRAINTS =
    "Print set of constraints relative to a state in a string.";

const char* DOC_DISPLAYTRANSITIONCONSTRAINTS =
    "Print set of constraints relative to a transition in a string.";

const char* DOC_DISPLAYTRANSITIONTARGETCONSTRAINTS =
    "Print set of constraints relative to a transition in a string.";

const char* DOC_DISPLAY =
    "Display the current graph. "
    "The graph is printed in DOT format.";

const char* DOC_INITIALIZE =
    "Initialize the graph. "
    "Performs final initialization of the constraint graph.";

const char* DOC_SETWAYPOINT =
    "Set waypoint configuration for a waypoint transition. "
    "Configures which edge and state to use at the specified waypoint index.";

const char* DOC_CREATEPLACEMENTCONSTRAINT =
    "Create placement constraint between object surfaces and environment "
    "surfaces. "
    "Creates constraints that ensure proper contact between object and "
    "environment.";

const char* DOC_CREATEPREPLACEMENTCONSTRAINT =
    "Create pre-placement constraint with specified width margin. "
    "Used for approaching placement configurations before final placement.";

const char* DOC_NEIGHBOREDGES =
    "Get the list of edges connected to this state.";

const char* DOC_GET_EQUIVALENT_TRANSITION =
    "Get equivalent transition"
    ""
    "  param transition: transition"
    "  return a weak pointer to the equivalent transition"
    ""
    "Transitions linking a regular node to a pregrasp node are equivalent to "
    "the loop transition of"
    "the state except for the target state. A motion leading to a pregrasp is "
    "usually composed of"
    "a sequence of local paths belonging to the loop transition, and a last "
    "local path belonging"
    "to the transition leading to the pregrasp state. When time parameterizing "
    "this sequence of"
    "local paths, the last one is considered as different and the time "
    "parameterization stops"
    "before it. This method enable to correct this issue by returning the loop "
    "transition when given"
    "the transition of the last local path. For any other transition, it "
    "returns the input.";

const char* DOC_SET_EQUIVALENT_TRANSITION =
    "Set equivalent transition"
    ""
    "  param transition: input transition,"
    "        equivalent: transition that is equivalent"
    "  return a weak pointer to the equivalent transition"
    ""
    "Transitions linking a regular node to a pregrasp node are equivalent to "
    "the loop transition of"
    "the state except for the target state. A motion leading to a pregrasp is "
    "usually composed of"
    "a sequence of local paths belonging to the loop transition, and a last "
    "local path belonging"
    "to the transition leading to the pregrasp state. When time parameterizing "
    "this sequence of"
    "local paths, the last one is considered as different and the time "
    "parameterization stops"
    "before it. This method enable to correct this issue by returning the loop "
    "transition when given"
    "the transition of the last local path. For any other transition, it "
    "returns the input.";
}  // namespace

namespace pyhpp {
namespace manipulation {

// =============================================================================
// Utility functions
// =============================================================================

std::vector<std::vector<double>> matrixToVectorVector(
    const Eigen::Ref<const Eigen::Matrix<double, -1, -1>>& input) {
  std::vector<std::vector<double>> result;
  result.reserve(input.rows());

  for (int i = 0; i < input.rows(); ++i) {
    std::vector<double> row;
    row.reserve(input.cols());
    for (int j = 0; j < input.cols(); ++j) {
      row.push_back(input(i, j));
    }
    result.push_back(std::move(row));
  }
  return result;
}

// =============================================================================
// Wrapper class constructors
// =============================================================================

PyWState::PyWState(const StatePtr_t& state) : obj(state) {}
std::string PyWState::name() const { return obj->name(); }
std::size_t PyWState::id() const { return obj->id(); }

boost::python::list PyWState::neighborEdges() {
  try {
    boost::python::list result;
    for (const auto& edge : obj->neighborEdges()) {
      if (edge) {
        result.append(PyWEdgePtr_t(new PyWEdge(edge)));
      }
    }
    return result;
  } catch (const std::exception& exc) {
    throw std::logic_error(exc.what());
  }
}

hpp::core::ConstraintSetPtr_t PyWState::configConstraint() const {
  return obj->configConstraint();
}

PyWEdge::PyWEdge(const EdgePtr_t& edge) : obj(edge) {}
std::size_t PyWEdge::id() const { return obj->id(); }
std::string PyWEdge::name() const { return obj->name(); }
std::size_t PyWEdge::nbWaypoints() const {
  using hpp::manipulation::graph::WaypointEdge;
  auto waypointEdge = HPP_DYNAMIC_PTR_CAST(WaypointEdge, obj);
  return waypointEdge ? waypointEdge->nbWaypoints() : 0;
}
bool PyWEdge::isWaypointTransition() const {
  using hpp::manipulation::graph::WaypointEdge;
  return HPP_DYNAMIC_PTR_CAST(WaypointEdge, obj) != nullptr;
}

PyWEdge PyWEdge::waypoint(int index) const {
  using hpp::manipulation::graph::WaypointEdge;
  auto waypointEdge = HPP_DYNAMIC_PTR_CAST(WaypointEdge, obj);
  if (!waypointEdge) {
    throw std::logic_error("Edge is not a WaypointEdge");
  }
  if (index < 0 ||
      static_cast<std::size_t>(index) > waypointEdge->nbWaypoints()) {
    throw std::logic_error("Waypoint index out of range");
  }
  return (PyWEdge(waypointEdge->waypoint(static_cast<std::size_t>(index))));
}

PyWGraph::PyWGraph(const hpp::manipulation::graph::GraphPtr_t& object)
    : obj(object) {}

PyWGraph::PyWGraph(const std::string& name, const PyWDevicePtr_t& d,
                   const PyWProblemPtr_t& problem)
    : obj(hpp::manipulation::graph::Graph::create(
          name, d->asManipulationDevice(), problem->asManipulationProblem())),
      robot(d),
      problem(problem) {}

// =============================================================================
// Configuration methods
// =============================================================================

void PyWGraph::maxIterations(size_type iterations) {
  obj->maxIterations(iterations);
}

size_type PyWGraph::maxIterations() const { return obj->maxIterations(); }

void PyWGraph::errorThreshold(const value_type& threshold) {
  obj->errorThreshold(threshold);
}

value_type PyWGraph::errorThreshold() const { return obj->errorThreshold(); }

// =============================================================================
// Graph construction
// =============================================================================

PyWStatePtr_t PyWGraph::createState(const std::string& nodeName, bool waypoint,
                                    int priority) {
  if (obj->stateSelector()) {
    hpp::manipulation::graph::StatePtr_t state =
        obj->stateSelector()->createState(nodeName, waypoint, priority);
    id[nodeName] = state->id();
    return std::shared_ptr<PyWState>(new PyWState(state));
  } else {
    throw std::logic_error("Graph has no state selector.");
  }
}

PyWEdgePtr_t PyWGraph::createTransition(PyWStatePtr_t nodeFrom,
                                        PyWStatePtr_t nodeTo,
                                        const std::string& transitionName,
                                        int w, PyWStatePtr_t isInState) {
  using namespace hpp::manipulation::graph;
  EdgePtr_t edge = nodeFrom->obj->linkTo(transitionName, nodeTo->obj, w,
                                         (State::EdgeFactory)Edge::create);
  edge->state(isInState->obj);
  id[transitionName] = edge->id();
  return std::shared_ptr<PyWEdge>(new PyWEdge(edge));
}

// Updated createWaypointTransition method
PyWEdgePtr_t PyWGraph::createWaypointTransition(
    PyWStatePtr_t nodeFrom, PyWStatePtr_t nodeTo, const std::string& edgeName,
    int nb, int w, PyWStatePtr_t isInState, bool automaticBuilder) {
  try {
    using namespace hpp::manipulation::graph;
    EdgePtr_t edge_pc = nodeFrom->obj->linkTo(
        edgeName, nodeTo->obj, w, (State::EdgeFactory)WaypointEdge::create);
    id[edgeName] = edge_pc->id();
    edge_pc->state(isInState->obj);

    auto waypoint_edge = HPP_DYNAMIC_PTR_CAST(WaypointEdge, edge_pc);
    waypoint_edge->nbWaypoints(nb);

    if (automaticBuilder) {
      PyWStatePtr_t previous = nodeFrom;

      for (int i = 0; i < nb; ++i) {
        std::string waypoint_state_name = edgeName + "_n" + std::to_string(i);
        std::string waypoint_edge_name = edgeName + "_e" + std::to_string(i);

        PyWStatePtr_t waypoint_state =
            createState(waypoint_state_name, true, 0);

        PyWEdgePtr_t waypoint_individual_edge = createTransition(
            previous, waypoint_state, waypoint_edge_name, -1, isInState);

        waypoint_edge->setWaypoint(i, waypoint_individual_edge->obj,
                                   waypoint_state->obj);

        previous = waypoint_state;
      }
    }
    return std::shared_ptr<PyWEdge>(new PyWEdge(edge_pc));

  } catch (const std::exception& exc) {
    throw std::logic_error(exc.what());
  }
}

PyWEdgePtr_t PyWGraph::createLevelSetTransition(PyWStatePtr_t nodeFrom,
                                                PyWStatePtr_t nodeTo,
                                                const std::string& edgeName,
                                                int w,
                                                PyWStatePtr_t isInState) {
  try {
    using namespace hpp::manipulation::graph;
    EdgePtr_t edge = nodeFrom->obj->linkTo(
        edgeName, nodeTo->obj, w, (State::EdgeFactory)LevelSetEdge::create);
    edge->state(isInState->obj);
    id[edgeName] = edge->id();
    return std::shared_ptr<PyWEdge>(new PyWEdge(edge));
  } catch (const std::exception& exc) {
    throw std::logic_error(exc.what());
  }
}

// =============================================================================
// Edge/State management
// =============================================================================

void PyWGraph::setContainingNode(PyWEdgePtr_t edge, PyWStatePtr_t state) {
  try {
    edge->obj->state(state->obj);
  } catch (std::exception& err) {
    throw std::logic_error(err.what());
  }
}

std::string PyWGraph::getContainingNode(PyWEdgePtr_t edge) {
  try {
    return edge->obj->state()->name();
  } catch (std::exception& err) {
    throw std::logic_error(err.what());
  }
}

void PyWGraph::setShort(PyWEdgePtr_t edge, bool isShort) {
  try {
    edge->obj->setShort(isShort);
  } catch (const std::exception& exc) {
    throw std::logic_error(exc.what());
  }
}

bool PyWGraph::isShort(PyWEdgePtr_t edge) {
  try {
    return edge->obj->isShort();
  } catch (const std::exception& exc) {
    throw std::logic_error(exc.what());
  }
}

boost::python::tuple PyWGraph::getNodesConnectedByTransition(
    PyWEdgePtr_t edge) {
  try {
    std::string nodeFrom = edge->obj->stateFrom()->name();
    std::string nodeTo = edge->obj->stateTo()->name();
    return boost::python::make_tuple(nodeFrom, nodeTo);
  } catch (const std::exception& exc) {
    throw std::logic_error(exc.what());
  }
}

void PyWGraph::setWeight(PyWEdgePtr_t edge, int weight) {
  try {
    edge->obj->stateFrom()->updateWeight(edge->obj, weight);
  } catch (const std::exception& exc) {
    throw std::logic_error(exc.what());
  }
}

size_t PyWGraph::getWeight(PyWEdgePtr_t edge) {
  try {
    return edge->obj->stateFrom()->getWeight(edge->obj);
  } catch (const std::exception& exc) {
    throw std::logic_error(exc.what());
  }
}

void PyWGraph::setWaypoint(PyWEdgePtr_t waypointEdge, int index,
                           PyWEdgePtr_t edge, PyWStatePtr_t state) {
  try {
    using namespace hpp::manipulation::graph;

    // Cast to WaypointEdge
    auto waypoint_edge = HPP_DYNAMIC_PTR_CAST(WaypointEdge, waypointEdge->obj);
    if (!waypoint_edge) {
      throw std::logic_error("Edge is not a WaypointEdge");
    }

    // Validate index
    if (index < 0 ||
        static_cast<std::size_t>(index) > waypoint_edge->nbWaypoints()) {
      throw std::logic_error("Invalid waypoint index");
    }

    // Set the waypoint
    waypoint_edge->setWaypoint(index, edge->obj, state->obj);

  } catch (const std::exception& exc) {
    throw std::logic_error(exc.what());
  }
}

PyWEdgePtr_t PyWGraph::transitionAtParam(hpp::core::PathVectorPtr_t path,
                                         value_type param) {
  EdgePtr_t edge = hpp::manipulation::graph::Graph::edgeAtParam(path, param);
  return std::shared_ptr<PyWEdge>(new PyWEdge(edge));
}

PyWEdgePtr_t PyWGraph::getTransition(const std::string& edgeName) {
  try {
    using namespace hpp::manipulation::graph;
    GraphComponentPtr_t component = obj->get(id[edgeName]).lock();
    EdgePtr_t edge = std::dynamic_pointer_cast<Edge>(component);
    if (edge) {
      return std::shared_ptr<PyWEdge>(new PyWEdge(edge));
    } else {
      std::ostringstream os;
      os << "No transition with name " << edgeName;
      throw std::logic_error(os.str().c_str());
    }
  } catch (const std::exception& exc) {
    throw std::logic_error(exc.what());
  }
}

PyWEdgePtr_t PyWGraph::equivalentTransition(PyWEdgePtr_t edge) {
  using namespace hpp::manipulation::graph;
  EdgePtr_t e = obj->equivalentEdge(edge->obj);
  return std::shared_ptr<PyWEdge>(new PyWEdge(e));
}

void PyWGraph::equivalentTransition(PyWEdgePtr_t edge,
                                    PyWEdgePtr_t equivalent) {
  obj->equivalentEdge(edge->obj, equivalent->obj);
}

PyWStatePtr_t PyWGraph::getState(const std::string& stateName) {
  try {
    using namespace hpp::manipulation::graph;
    GraphComponentPtr_t component = obj->get(id[stateName]).lock();
    StatePtr_t state = std::dynamic_pointer_cast<State>(component);
    if (state) {
      return std::shared_ptr<PyWState>(new PyWState(state));
    } else {
      std::ostringstream os;
      os << "No state with name " << stateName;
      throw std::logic_error(os.str().c_str());
    }
  } catch (const std::exception& exc) {
    throw std::logic_error(exc.what());
  }
}

boost::python::list PyWGraph::getTransitions() {
  try {
    using namespace hpp::manipulation::graph;
    boost::python::list transitions;
    for (auto const& [name, cid] : id) {
      GraphComponentPtr_t comp = obj->get((size_t)cid).lock();
      EdgePtr_t edge = HPP_DYNAMIC_PTR_CAST(Edge, comp);
      if (edge) {
        transitions.append(std::shared_ptr<PyWEdge>(new PyWEdge(edge)));
      }
    }
    return transitions;
  } catch (const std::exception& exc) {
    throw std::logic_error(exc.what());
  }
}

boost::python::list PyWGraph::getStates() {
  try {
    using namespace hpp::manipulation::graph;
    boost::python::list states;
    for (auto const& [name, cid] : id) {
      GraphComponentPtr_t comp = obj->get((size_t)cid).lock();
      StatePtr_t state = HPP_DYNAMIC_PTR_CAST(State, comp);
      if (state) {
        states.append(std::shared_ptr<PyWState>(new PyWState(state)));
      }
    }
    return states;
  } catch (const std::exception& exc) {
    throw std::logic_error(exc.what());
  }
}

boost::python::list PyWGraph::getTransitionNames() {
  try {
    using namespace hpp::manipulation::graph;
    boost::python::list transitions;
    for (auto const& [name, cid] : id) {
      GraphComponentPtr_t comp = obj->get((size_t)cid).lock();
      EdgePtr_t edge = HPP_DYNAMIC_PTR_CAST(Edge, comp);
      if (edge) {
        transitions.append(name);
      }
    }
    return transitions;
  } catch (const std::exception& exc) {
    throw std::logic_error(exc.what());
  }
}

boost::python::list PyWGraph::getStateNames() {
  try {
    using namespace hpp::manipulation::graph;
    boost::python::list states;
    for (auto const& [name, cid] : id) {
      GraphComponentPtr_t comp = obj->get((size_t)cid).lock();
      StatePtr_t state = HPP_DYNAMIC_PTR_CAST(State, comp);
      if (state) {
        states.append(name);
      }
    }
    return states;
  } catch (const std::exception& exc) {
    throw std::logic_error(exc.what());
  }
}

// =============================================================================
// State queries
// =============================================================================

std::string PyWGraph::getStateFromConfiguration(ConfigurationIn_t input) {
  try {
    hpp::manipulation::graph::StatePtr_t state = obj->getState(input);
    return state->name();
  } catch (std::exception& e) {
    throw std::logic_error(e.what());
  }
}

// =============================================================================
// Constraint management
// =============================================================================

void PyWGraph::addNumericalConstraint(PyWStatePtr_t node,
                                      const ImplicitPtr_t& constraint) {
  node->obj->addNumericalConstraint(constraint);
}

void PyWGraph::addNumericalConstraintsToState(
    PyWStatePtr_t component, const boost::python::list& py_constraints) {
  auto constraints =
      extract_vector<std::shared_ptr<hpp::constraints::Implicit>>(
          py_constraints);
  if (constraints.size() > 0) {
    try {
      for (size_t i = 0; i < constraints.size(); ++i) {
        component->obj->addNumericalConstraint(constraints[i]);
      }
    } catch (std::exception& err) {
      throw std::logic_error(err.what());
    }
  }
}

void PyWGraph::addNumericalConstraintsToTransition(
    PyWEdgePtr_t component, const boost::python::list& py_constraints) {
  auto constraints =
      extract_vector<std::shared_ptr<hpp::constraints::Implicit>>(
          py_constraints);
  if (constraints.size() > 0) {
    try {
      for (size_t i = 0; i < constraints.size(); ++i) {
        component->obj->addNumericalConstraint(constraints[i]);
      }
    } catch (std::exception& err) {
      throw std::logic_error(err.what());
    }
  }
}

void PyWGraph::addNumericalConstraintsToGraph(
    const boost::python::list& py_constraints) {
  auto constraints =
      extract_vector<std::shared_ptr<hpp::constraints::Implicit>>(
          py_constraints);
  if (constraints.size() > 0) {
    try {
      for (size_t i = 0; i < constraints.size(); ++i) {
        obj->addNumericalConstraint(constraints[i]);
      }
    } catch (std::exception& err) {
      throw std::logic_error(err.what());
    }
  }
}

void PyWGraph::addNumericalConstraintsForPath(
    PyWStatePtr_t component, const boost::python::list& py_constraints) {
  auto constraints =
      extract_vector<std::shared_ptr<hpp::constraints::Implicit>>(
          py_constraints);
  if (constraints.size() > 0) {
    try {
      for (size_t i = 0; i < constraints.size(); ++i) {
        component->obj->addNumericalConstraintForPath(constraints[i]);
      }
    } catch (std::exception& err) {
      throw std::logic_error(err.what());
    }
  }
}

boost::python::list PyWGraph::getNumericalConstraintsForState(
    PyWStatePtr_t component) {
  return to_python_list(component->obj->numericalConstraints());
}
boost::python::list PyWGraph::getNumericalConstraintsForEdge(
    PyWEdgePtr_t component) {
  return to_python_list(component->obj->numericalConstraints());
}
boost::python::list PyWGraph::getNumericalConstraintsForGraph() {
  return to_python_list(obj->numericalConstraints());
}

void PyWGraph::resetConstraints(PyWStatePtr_t component) {
  component->obj->resetNumericalConstraints();
}

void PyWGraph::registerConstraints(const ImplicitPtr_t& constraint,
                                   const ImplicitPtr_t& complement,
                                   const ImplicitPtr_t& both) {
  try {
    constraintsAndComplements.push_back(
        ConstraintAndComplement_t(constraint, complement, both));
  } catch (const std::exception& exc) {
    throw std::logic_error(exc.what());
  }
}

// =============================================================================
// Configuration error checking
// =============================================================================

boost::python::tuple PyWGraph::getConfigErrorForState(PyWStatePtr_t component,
                                                      ConfigurationIn_t input) {
  try {
    hpp::core::vector_t error;
    bool res = obj->getConfigErrorForState(input, component->obj, error);
    return boost::python::make_tuple(error, res);
  } catch (const std::exception& exc) {
    throw std::logic_error(exc.what());
  }
}

boost::python::tuple PyWGraph::getConfigErrorForTransition(
    PyWEdgePtr_t edge, ConfigurationIn_t input) {
  try {
    // Check if steering method is properly initialized
    if (!edge->obj->parentGraph()->problem()->manipulationSteeringMethod() ||
        !edge->obj->parentGraph()
             ->problem()
             ->manipulationSteeringMethod()
             ->innerSteeringMethod()) {
      throw std::logic_error("Could not initialize the steering method.");
    }
    hpp::core::vector_t error;
    bool res = obj->getConfigErrorForEdge(input, edge->obj, error);
    return boost::python::make_tuple(error, res);
  } catch (const std::exception& exc) {
    throw std::logic_error(exc.what());
  }
}

boost::python::tuple PyWGraph::getConfigErrorForTransitionLeaf(
    const PyWEdgePtr_t& edge, ConfigurationIn_t leafConfig,
    ConfigurationIn_t config) const {
  hpp::core::vector_t error;
  bool res =
      obj->getConfigErrorForEdgeLeaf(leafConfig, config, edge->obj, error);
  return boost::python::make_tuple(error, res);
}

boost::python::tuple PyWGraph::getConfigErrorForTransitionTarget(
    const PyWEdgePtr_t& edge, ConfigurationIn_t leafConfig,
    ConfigurationIn_t config) const {
  hpp::core::vector_t error;
  bool res =
      obj->getConfigErrorForEdgeTarget(leafConfig, config, edge->obj, error);
  return boost::python::make_tuple(error, res);
}

// =============================================================================
// Constraint application
// =============================================================================

boost::python::tuple PyWGraph::applyStateConstraints(PyWStatePtr_t state,
                                                     ConfigurationIn_t input) {
  using namespace hpp::manipulation;
  ConstraintSetPtr_t constraint(state->obj->configConstraint());
  value_type residualError(std::numeric_limits<value_type>::quiet_NaN());
  Configuration_t output(input);
  bool success(constraint->apply(output));

  if (hpp::core::ConfigProjectorPtr_t configProjector =
          constraint->configProjector()) {
    residualError = configProjector->residualError();
  }
  return boost::python::make_tuple(success, output, residualError);
}

boost::python::tuple PyWGraph::applyLeafConstraints(PyWEdgePtr_t transition,
                                                    ConfigurationIn_t q_rhs,
                                                    ConfigurationIn_t input) {
  using namespace hpp::manipulation;
  ConstraintSetPtr_t constraint(transition->obj->pathConstraint());
  value_type residualError(std::numeric_limits<value_type>::quiet_NaN());
  Configuration_t output(input);
  bool success(true);

  if (constraint->configProjector()) {
    constraint->configProjector()->rightHandSideFromConfig(q_rhs);
    success = constraint->apply(output);
    residualError = constraint->configProjector()->residualError();
  }
  return boost::python::make_tuple(success, output, residualError);
}

boost::python::tuple PyWGraph::generateTargetConfig(PyWEdgePtr_t transition,
                                                    ConfigurationIn_t q_rhs,
                                                    ConfigurationIn_t input) {
  using namespace hpp::manipulation;
  const size_type size(obj->robot()->configSize());
  if (q_rhs.size() != size || input.size() != size) {
    std::ostringstream os;
    os << "Configurations of sizes " << q_rhs.size() << " and " << input.size()
       << " should be of size " << size << ".";
    throw std::invalid_argument(os.str());
  }
  ConstraintSetPtr_t constraint(transition->obj->targetConstraint());
  value_type residualError(std::numeric_limits<value_type>::quiet_NaN());
  Configuration_t output(input);
  bool success(true);

  success = transition->obj->generateTargetConfig(q_rhs, output);

  hpp::core::ConfigProjectorPtr_t configProjector(
      transition->obj->targetConstraint()->configProjector());
  if (configProjector) {
    residualError = configProjector->residualError();
  }

  return boost::python::make_tuple(success, output, residualError);
}

// =============================================================================
// Level set edges
// =============================================================================

void PyWGraph::addLevelSetFoliation(PyWEdgePtr_t edge,
                                    const boost::python::list& condNC,
                                    const boost::python::list& paramNC) {
  try {
    using namespace hpp::manipulation::graph;
    auto levelSetEdge = HPP_DYNAMIC_PTR_CAST(LevelSetEdge, edge->obj);
    if (!levelSetEdge) {
      throw std::logic_error("Edge is not a LevelSetEdge");
    }

    auto condConstraints = extract_vector<ImplicitPtr_t>(condNC);
    auto paramConstraints = extract_vector<ImplicitPtr_t>(paramNC);

    for (const auto& constraint : condConstraints) {
      levelSetEdge->insertConditionConstraint(constraint);
    }
    for (const auto& constraint : paramConstraints) {
      levelSetEdge->insertParamConstraint(constraint);
    }
  } catch (std::exception& err) {
    throw std::logic_error(err.what());
  }
}

// =============================================================================
// Security margins and collision
// =============================================================================

boost::python::list PyWGraph::getSecurityMarginMatrixForTransition(
    PyWEdgePtr_t edge) {
  try {
    std::vector<std::vector<double>> matrix =
        matrixToVectorVector(edge->obj->securityMargins());

    boost::python::list result;
    for (const auto& row : matrix) {
      result.append(to_python_list(row));
    }
    return result;
  } catch (const std::exception& exc) {
    throw std::logic_error(exc.what());
  }
}

void PyWGraph::setSecurityMarginForTransition(PyWEdgePtr_t edge,
                                              const char* joint1,
                                              const char* joint2,
                                              double margin) {
  using namespace hpp::manipulation;
  try {
    JointPtr_t j1(obj->robot()->getJointByName(joint1));
    JointPtr_t j2(obj->robot()->getJointByName(joint2));

    size_type i1 = j1 ? j1->index() : 0;
    size_type i2 = j2 ? j2->index() : 0;

    edge->obj->securityMarginForPair(i1, i2, margin);
  } catch (const std::exception& exc) {
    throw std::logic_error(exc.what());
  }
}

boost::python::list PyWGraph::getRelativeMotionMatrix(PyWEdgePtr_t edge) {
  try {
    Eigen::MatrixXi intMatrix = edge->obj->relativeMotion().cast<int>();

    std::vector<std::vector<int>> matrix;
    matrix.reserve(intMatrix.rows());

    for (int i = 0; i < intMatrix.rows(); ++i) {
      std::vector<int> row;
      row.reserve(intMatrix.cols());
      for (int j = 0; j < intMatrix.cols(); ++j) {
        row.push_back(intMatrix(i, j));
      }
      matrix.push_back(std::move(row));
    }

    boost::python::list result;
    for (const auto& row : matrix) {
      result.append(to_python_list(row));
    }
    return result;
  } catch (const std::exception& exc) {
    throw std::logic_error(exc.what());
  }
}

void PyWGraph::removeCollisionPairFromTransition(PyWEdgePtr_t edge,
                                                 const char* joint1,
                                                 const char* joint2) {
  try {
    using hpp::core::RelativeMotion;
    RelativeMotion::matrix_type m(edge->obj->relativeMotion());
    DevicePtr_t robot = obj->robot();

    auto j1 = robot->getJointByName(joint1);
    auto j2 = robot->getJointByName(joint2);

    hpp::manipulation::JointIndex i1 = j1->index();
    hpp::manipulation::JointIndex i2 = j2->index();

    m(i1, i2) = m(i2, i1) = RelativeMotion::Constrained;
    edge->obj->relativeMotion(m);
  } catch (std::exception& err) {
    throw std::logic_error(err.what());
  }
}

PathValidationPtr_t PyWEdge::pathValidation() const {
  return obj->pathValidation();
}

hpp::core::ConstraintSetPtr_t PyWEdge::targetConstraint() const {
  return obj->targetConstraint();
}

pyhpp::core::PyWPathValidationPtr_t PyWEdge::pyPathValidation() const {
  return std::make_shared<pyhpp::core::PathValidation>(obj->pathValidation());
}

bool PyWEdge::operator==(const PyWEdge& other) const {
  return obj == other.obj;
}

// =============================================================================
// Subgraph management
// =============================================================================

void PyWGraph::createSubGraph(const char* subgraphName,
                              hpp::core::RoadmapPtr_t roadmap) {
  using namespace hpp::manipulation;
  try {
    graph::GuidedStateSelectorPtr_t ns =
        graph::GuidedStateSelector::create(subgraphName, roadmap);
    obj->stateSelector(ns);
  } catch (const std::exception& exc) {
    throw std::logic_error(exc.what());
  }
}

void PyWGraph::setTargetNodeList(const boost::python::list& py_nodes) {
  using namespace hpp::manipulation;
  auto nodes = extract_vector<PyWStatePtr_t>(py_nodes);
  graph::GuidedStateSelectorPtr_t ns =
      HPP_DYNAMIC_PTR_CAST(graph::GuidedStateSelector, obj->stateSelector());
  if (!ns) {
    throw std::logic_error(
        "The state selector is not of type GuidedStateSelector.");
  }

  try {
    graph::States_t nl;
    for (size_t i = 0; i < nodes.size(); ++i) {
      nl.push_back(nodes[i]->obj);
    }
    ns->setStateList(nl);
  } catch (const std::exception& exc) {
    throw std::logic_error(exc.what());
  }
}

// =============================================================================
// Display and debugging
// =============================================================================

std::string PyWGraph::displayStateConstraints(PyWStatePtr_t state) {
  using namespace hpp::manipulation;
  try {
    ConstraintSetPtr_t cs(obj->configConstraint(state->obj));
    std::ostringstream oss;
    oss << (*cs);
    return oss.str();
  } catch (const std::exception& exc) {
    throw std::logic_error(exc.what());
  }
}

std::string PyWGraph::displayTransitionConstraints(PyWEdgePtr_t edge) {
  using namespace hpp::manipulation;
  try {
    ConstraintSetPtr_t cs(obj->pathConstraint(edge->obj));
    std::ostringstream oss;
    oss << (*cs);
    return oss.str();
  } catch (const std::exception& exc) {
    throw std::logic_error(exc.what());
  }
}

std::string PyWGraph::displayTransitionTargetConstraints(PyWEdgePtr_t edge) {
  using namespace hpp::manipulation;
  try {
    ConstraintSetPtr_t cs(obj->targetConstraint(edge->obj));
    std::ostringstream oss;
    oss << (*cs);
    return oss.str();
  } catch (const std::exception& exc) {
    throw std::logic_error(exc.what());
  }
}

void PyWGraph::display(const char* filename) {
  try {
    std::ofstream dotfile;
    dotfile.open(filename);
    obj->dotPrint(dotfile);
    dotfile.close();
  } catch (const std::exception& exc) {
    throw std::logic_error(exc.what());
  }
}

// =============================================================================
// Initialization
// =============================================================================

void PyWGraph::initialize() {
  try {
    obj->clearConstraintsAndComplement();
    for (std::size_t i = 0; i < constraintsAndComplements.size(); ++i) {
      const ConstraintAndComplement_t& c = constraintsAndComplements[i];
      obj->registerConstraints(c.constraint, c.complement, c.both);
    }
    obj->initialize();
  } catch (const std::exception& exc) {
    throw std::logic_error(exc.what());
  }
}

typedef hpp::pinocchio::vector3_t vector3_t;
typedef std::vector<vector3_t> Shape_t;
typedef std::pair<JointPtr_t, Shape_t> JointAndShape_t;
typedef std::vector<JointAndShape_t> JointAndShapes_t;
typedef hpp::constraints::ImplicitPtr_t ImplicitPtr_t;
boost::python::tuple PyWGraph::createPlacementConstraint(
    const std::string& name, const boost::python::list& py_surface1,
    const boost::python::list& py_surface2, const value_type& margin = 1e-4) {
  try {
    auto surface1 = extract_vector<std::string>(py_surface1);
    auto surface2 = extract_vector<std::string>(py_surface2);

    bool explicit_(true);
    if (!robot->asManipulationDevice())
      throw std::runtime_error("No robot loaded");
    JointAndShapes_t floorSurfaces, objectSurfaces, l;

    for (std::vector<std::string>::const_iterator it1 = surface1.begin();
         it1 != surface1.end(); ++it1) {
      if (!robot->asManipulationDevice()->jointAndShapes.has(*it1))
        throw std::runtime_error("First list of triangles not found.");
      l = robot->asManipulationDevice()->jointAndShapes.get(*it1);
      objectSurfaces.insert(objectSurfaces.end(), l.begin(), l.end());

      for (auto js : l) {
        JointPtr_t j(js.first);
        if ((j->parentJoint()) ||
            ((*j->configurationSpace() !=
              *hpp::pinocchio::LiegroupSpace::SE3()) &&
             (*j->configurationSpace() !=
              *hpp::pinocchio::LiegroupSpace::R3xSO3()))) {
          explicit_ = false;
        }
      }
    }

    for (std::vector<std::string>::const_iterator it2 = surface2.begin();
         it2 != surface2.end(); ++it2) {
      if (robot->asManipulationDevice()->jointAndShapes.has(*it2)) {
        l = robot->asManipulationDevice()->jointAndShapes.get(*it2);
      } else if (problem->jointAndShapes.has(*it2)) {
        l = problem->jointAndShapes.get(*it2);
      } else {
        throw std::runtime_error("Second list of triangles not found.");
      }
      floorSurfaces.insert(floorSurfaces.end(), l.begin(), l.end());
    }

    if (explicit_) {
      typedef hpp::constraints::explicit_::ConvexShapeContact Constraint_t;
      Constraint_t::Constraints_t constraints(
          Constraint_t::createConstraintAndComplement(
              name, robot->asManipulationDevice(), floorSurfaces,
              objectSurfaces, margin));

      assert(hpp::dynamic_pointer_cast<hpp::constraints::ConvexShapeContact>(
          std::get<0>(constraints)->functionPtr()));
      hpp::constraints::ConvexShapeContactPtr_t contactFunction(
          hpp::static_pointer_cast<hpp::constraints::ConvexShapeContact>(
              std::get<0>(constraints)->functionPtr()));
      contactFunction->setNormalMargin(margin);

      constraintsAndComplements.push_back(ConstraintAndComplement_t(
          std::get<0>(constraints), std::get<1>(constraints),
          std::get<2>(constraints)));

      return boost::python::make_tuple(std::get<0>(constraints),
                                       std::get<1>(constraints),
                                       std::get<2>(constraints));

    } else {
      using hpp::constraints::ComparisonTypes_t;
      using hpp::constraints::Equality;
      using hpp::constraints::EqualToZero;
      using hpp::constraints::Implicit;

      std::pair<hpp::constraints::ConvexShapeContactPtr_t,
                hpp::constraints::ConvexShapeContactComplementPtr_t>
          functions(hpp::constraints::ConvexShapeContactComplement::createPair(
              name, robot->asManipulationDevice(), floorSurfaces,
              objectSurfaces));

      functions.first->setNormalMargin(margin);

      auto constraint = Implicit::create(functions.first, 5 * EqualToZero);
      auto complement = Implicit::create(
          functions.second,
          ComparisonTypes_t(functions.second->outputSize(), Equality));

      return boost::python::make_tuple(constraint, complement,
                                       boost::python::object());
    }

  } catch (const std::exception& exc) {
    throw std::logic_error(exc.what());
  }
}

boost::python::tuple PyWGraph::createPlacementConstraint1(
    const std::string& name, const boost::python::list& py_surface1,
    const boost::python::list& py_surface2, const value_type& margin) {
  return createPlacementConstraint(name, py_surface1, py_surface2, margin);
}
boost::python::tuple PyWGraph::createPlacementConstraint2(
    const std::string& name, const boost::python::list& py_surface1,
    const boost::python::list& py_surface2) {
  return createPlacementConstraint(name, py_surface1, py_surface2);
}

ImplicitPtr_t PyWGraph::createPrePlacementConstraint(
    const std::string& name, const boost::python::list& py_surface1,
    const boost::python::list& py_surface2, const value_type& width,
    const value_type& margin = 1e-4) {
  try {
    auto surface1 = extract_vector<std::string>(py_surface1);
    auto surface2 = extract_vector<std::string>(py_surface2);

    if (!robot->asManipulationDevice())
      throw std::runtime_error("No robot loaded");
    JointAndShapes_t floorSurfaces, objectSurfaces, l;

    for (std::vector<std::string>::const_iterator it1 = surface1.begin();
         it1 != surface1.end(); ++it1) {
      if (!robot->asManipulationDevice()->jointAndShapes.has(*it1))
        throw std::runtime_error("First list of triangles not found.");
      l = robot->asManipulationDevice()->jointAndShapes.get(*it1);
      objectSurfaces.insert(objectSurfaces.end(), l.begin(), l.end());
    }

    for (std::vector<std::string>::const_iterator it2 = surface2.begin();
         it2 != surface2.end(); ++it2) {
      if (robot->asManipulationDevice()->jointAndShapes.has(*it2)) {
        l = robot->asManipulationDevice()->jointAndShapes.get(*it2);
      } else if (problem->jointAndShapes.has(*it2)) {
        l = problem->jointAndShapes.get(*it2);
      } else {
        throw std::runtime_error("Second list of triangles not found.");
      }
      floorSurfaces.insert(floorSurfaces.end(), l.begin(), l.end());
    }

    hpp::constraints::ConvexShapeContactPtr_t cvxShape(
        hpp::constraints::ConvexShapeContact::create(
            name, robot->asManipulationDevice(), floorSurfaces,
            objectSurfaces));
    cvxShape->setNormalMargin(margin + width);

    return hpp::constraints::Implicit::create(
        cvxShape, 5 * hpp::constraints::EqualToZero);

  } catch (const std::exception& exc) {
    throw std::logic_error(exc.what());
  }
}
ImplicitPtr_t PyWGraph::createPrePlacementConstraint1(
    const std::string& name, const boost::python::list& py_surface1,
    const boost::python::list& py_surface2, const value_type& width,
    const value_type& margin) {
  return createPrePlacementConstraint(name, py_surface1, py_surface2, width,
                                      margin);
}
ImplicitPtr_t PyWGraph::createPrePlacementConstraint2(
    const std::string& name, const boost::python::list& py_surface1,
    const boost::python::list& py_surface2, const value_type& width) {
  return createPrePlacementConstraint(name, py_surface1, py_surface2, width);
}

boost::python::list PyWGraph::createGraspConstraint(const std::string& name,
                                                    const std::string& gripper,
                                                    const std::string& handle) {
  boost::python::list result;

  GripperPtr_t g =
      robot->asManipulationDevice()->grippers.get(gripper, GripperPtr_t());
  if (!g) throw std::runtime_error("No gripper with name " + gripper + ".");
  HandlePtr_t h =
      robot->asManipulationDevice()->handles.get(handle, HandlePtr_t());
  if (!h) throw std::runtime_error("No handle with name " + handle + ".");
  const std::string cname = name + "/complement";
  const std::string bname = name + "/hold";
  ImplicitPtr_t constraint(h->createGrasp(g, name));
  ImplicitPtr_t complement(h->createGraspComplement(g, cname));
  ImplicitPtr_t both(h->createGraspAndComplement(g, bname));

  result.append(constraint);
  result.append(complement);
  result.append(both);

  constraintsAndComplements.push_back(
      ConstraintAndComplement_t(constraint, complement, both));

  return result;
}

ImplicitPtr_t PyWGraph::createPreGraspConstraint(const std::string& name,
                                                 const std::string& gripper,
                                                 const std::string& handle) {
  GripperPtr_t g =
      robot->asManipulationDevice()->grippers.get(gripper, GripperPtr_t());
  if (!g) throw std::runtime_error("No gripper with name " + gripper + ".");
  HandlePtr_t h =
      robot->asManipulationDevice()->handles.get(handle, HandlePtr_t());
  if (!h) throw std::runtime_error("No handle with name " + handle + ".");

  value_type c = h->clearance() + g->clearance();
  ImplicitPtr_t constraint = h->createPreGrasp(g, c, name);
  return constraint;
}

static void graphCapsuleDestructor(PyObject* capsule) {
  auto* ptr = static_cast<GraphPtr_t*>(
      PyCapsule_GetPointer(capsule, "hpp.manipulation.graph.GraphPtr"));
  if (ptr) {
    delete ptr;
  }
}

/// Create a PyCapsule containing a copy of the GraphPtr_t shared_ptr
/// This allows external modules to extract the native C++ pointer
PyObject* getGraphCapsule(const PyWGraph& self) {
  auto* ptr = new GraphPtr_t(self.obj);
  return PyCapsule_New(ptr, "hpp.manipulation.graph.GraphPtr",
                       graphCapsuleDestructor);
}

// =============================================================================
// Boost.Python bindings
// =============================================================================

using namespace boost::python;

void exposeGraph() {
  // DocClass(State)
  class_<PyWState, PyWStatePtr_t>("State", DocClassDoc(), no_init)
      .def("name", &PyWState::name, DocClassMethod(name))
      .def("id", &PyWState::id, DocClassMethod(id))
      .def("configConstraint", &PyWState::configConstraint)
      .PYHPP_DEFINE_METHOD1(PyWState, neighborEdges, DOC_NEIGHBOREDGES);

  // DocClass(Edge)
  class_<PyWEdge, PyWEdgePtr_t>("Transition", DocClassDoc(), no_init)
      .def("id", &PyWEdge::id, DocClassMethod(id))
      .def("name", &PyWEdge::name, DocClassMethod(name))
      .def("isWaypointTransition", &PyWEdge::isWaypointTransition,
           DocClassMethod(isWaypointEdge))
      .def("nbWaypoints", &PyWEdge::nbWaypoints, DocClassMethod(nbWaypoints))
      .def("waypoint", &PyWEdge::waypoint, DocClassMethod(waypoint))
      .def("nbWaypoints", &PyWEdge::nbWaypoints, DocClassMethod(nbWaypoints))
      .def("targetConstraint", &PyWEdge::targetConstraint,
           DocClassMethod(targetConstraint))
      .def("pathValidation", &PyWEdge::pyPathValidation,
           DocClassMethod(pathValidation))
      .def(self == self);

  // DocClass(Graph)
  class_<PyWGraph, PyWGraphPtr_t>(
      "Graph", DocClassDoc(),
      init<const std::string&, const PyWDevicePtr_t&, const PyWProblemPtr_t&>())

      .def(
          "_get_native_graph", &getGraphCapsule,
          "Return a capsule wrapping the native C++ Graph object (for external "
          "interop).")
      .def_readwrite("robot", &PyWGraph::robot,
                     "The robot device of the constraint graph.")
      // Configuration methods
      .def("maxIterations",
           static_cast<hpp::manipulation::size_type (PyWGraph::*)() const>(
               &PyWGraph::maxIterations),
           "Get maximal number of iterations in config projector.")
      .def("maxIterations",
           static_cast<void (PyWGraph::*)(hpp::manipulation::size_type)>(
               &PyWGraph::maxIterations),
           "Set maximal number of iterations.")
      .def("errorThreshold",
           static_cast<hpp::manipulation::value_type (PyWGraph::*)() const>(
               &PyWGraph::errorThreshold),
           "Get error threshold in config projector.")
      .def(
          "errorThreshold",
          static_cast<void (PyWGraph::*)(const hpp::manipulation::value_type&)>(
              &PyWGraph::errorThreshold),
          "Set error threshold.")

      // Graph construction
      .PYHPP_DEFINE_METHOD1(PyWGraph, createState, DOC_CREATESTATE)
      .PYHPP_DEFINE_METHOD1(PyWGraph, createTransition, DOC_CREATETRANSITION)
      .PYHPP_DEFINE_METHOD1(PyWGraph, createWaypointTransition,
                            DOC_CREATEWAYPOINTTRANSITION)
      .PYHPP_DEFINE_METHOD1(PyWGraph, createLevelSetTransition,
                            DOC_CREATELEVELSETTRANSITION)

      // Transition/State management
      .PYHPP_DEFINE_METHOD1(PyWGraph, setContainingNode, DOC_SETCONTAININGNODE)
      .PYHPP_DEFINE_METHOD1(PyWGraph, getContainingNode, DOC_GETCONTAININGNODE)
      .PYHPP_DEFINE_METHOD1(PyWGraph, setShort, DOC_SETSHORT)
      .PYHPP_DEFINE_METHOD1(PyWGraph, isShort, DOC_ISSHORT)
      .PYHPP_DEFINE_METHOD1(PyWGraph, getNodesConnectedByTransition,
                            DOC_GETNODESCONNECTEDBYTRANSITION)
      .PYHPP_DEFINE_METHOD1(PyWGraph, setWeight, DOC_SETWEIGHT)
      .PYHPP_DEFINE_METHOD1(PyWGraph, getWeight, DOC_GETWEIGHT)
      .PYHPP_DEFINE_METHOD1(PyWGraph, setWaypoint, DOC_SETWAYPOINT)
      .def("getState", &PyWGraph::getState,
           "Return the state with the given name.")
      .def("getTransition", &PyWGraph::getTransition,
           "Return the transition with the given name.")
      .def("getStates", &PyWGraph::getStates,
           "Return a list of all states in the constraint graph.")
      .def("getTransitions", &PyWGraph::getTransitions,
           "Return a list of all transitions in the constraint graph.")
      .def("getStateNames", &PyWGraph::getStateNames,
           "Return a list of state names.")
      .def("getTransitionNames", &PyWGraph::getTransitionNames,
           "Return a list of transition names.")

      // State queries
      .PYHPP_DEFINE_METHOD1(PyWGraph, getStateFromConfiguration, DOC_GETSTATE)

      // Constraint management
      .PYHPP_DEFINE_METHOD1(PyWGraph, addNumericalConstraint,
                            DOC_ADDNUMERICALCONSTRAINT)
      .PYHPP_DEFINE_METHOD1(PyWGraph, addNumericalConstraintsToState,
                            DOC_ADDNUMERICALCONSTRAINTSTOSTATE)
      .PYHPP_DEFINE_METHOD1(PyWGraph, addNumericalConstraintsToTransition,
                            DOC_ADDNUMERICALCONSTRAINTSTOTRANSITION)
      .def("addNumericalConstraintsToGraph",
           &PyWGraph::addNumericalConstraintsToGraph,
           "Add a list of numerical constraints to all transitions in the "
           "graph.")
      .PYHPP_DEFINE_METHOD1(PyWGraph, addNumericalConstraintsForPath,
                            DOC_ADDNUMERICALCONSTRAINTSFORPATH)
      .PYHPP_DEFINE_METHOD1(PyWGraph, getNumericalConstraintsForState,
                            DOC_GETNUMERICALCONSTRAINTSFORSTATE)
      .PYHPP_DEFINE_METHOD1(PyWGraph, getNumericalConstraintsForEdge,
                            DOC_GETNUMERICALCONSTRAINTSFOREDGE)
      .PYHPP_DEFINE_METHOD1(PyWGraph, getNumericalConstraintsForGraph,
                            DOC_GETNUMERICALCONSTRAINTSFORGRAPH)
      .PYHPP_DEFINE_METHOD1(PyWGraph, resetConstraints, DOC_RESETCONSTRAINTS)
      .PYHPP_DEFINE_METHOD1(PyWGraph, registerConstraints,
                            DOC_REGISTERCONSTRAINTS)

      .def("createPlacementConstraint", &PyWGraph::createPlacementConstraint1,
           DOC_CREATEPLACEMENTCONSTRAINT)
      .def("createPlacementConstraint", &PyWGraph::createPlacementConstraint2,
           DOC_CREATEPLACEMENTCONSTRAINT)
      .def("createPrePlacementConstraint",
           &PyWGraph::createPrePlacementConstraint1,
           DOC_CREATEPREPLACEMENTCONSTRAINT)
      .def("createPrePlacementConstraint",
           &PyWGraph::createPrePlacementConstraint2,
           DOC_CREATEPREPLACEMENTCONSTRAINT)
      .def("createGraspConstraint", &PyWGraph::createGraspConstraint,
           "Create grasp, complement and hold constraints for a gripper-handle "
           "pair. Returns a list [grasp, complement, hold].")
      .def("createPreGraspConstraint", &PyWGraph::createPreGraspConstraint,
           "Create a pre-grasp constraint for a gripper-handle pair.")
      // Configuration error checking
      .PYHPP_DEFINE_METHOD1(PyWGraph, getConfigErrorForState,
                            DOC_GETCONFIGERRORFORSTATE)
      .PYHPP_DEFINE_METHOD1(PyWGraph, getConfigErrorForTransition,
                            DOC_GETCONFIGERRORFORTRANSITION)
      .PYHPP_DEFINE_METHOD1(PyWGraph, getConfigErrorForTransitionLeaf,
                            DOC_GETCONFIGERRORFORTRANSITIONLEAF)
      .PYHPP_DEFINE_METHOD1(PyWGraph, getConfigErrorForTransitionTarget,
                            DOC_GETCONFIGERRORFORTRANSITIONTARGET)

      // Constraint application
      .PYHPP_DEFINE_METHOD1(PyWGraph, applyStateConstraints,
                            DOC_APPLYSTATECONSTRAINTS)
      .PYHPP_DEFINE_METHOD1(PyWGraph, applyLeafConstraints,
                            DOC_APPLYLEAFCONSTRAINTS)
      .PYHPP_DEFINE_METHOD1(PyWGraph, generateTargetConfig,
                            DOC_GENERATETARGETCONFIG)

      // Level set transitions
      .PYHPP_DEFINE_METHOD1(PyWGraph, addLevelSetFoliation,
                            DOC_ADDLEVELSETFOLIATION)

      // Security margins and collision
      .PYHPP_DEFINE_METHOD1(PyWGraph, getSecurityMarginMatrixForTransition,
                            DOC_GETSECURITYMARGINMATRIXFORTRANSITION)
      .PYHPP_DEFINE_METHOD1(PyWGraph, setSecurityMarginForTransition,
                            DOC_SETSECURITYMARGINFORTRANSITION)
      .PYHPP_DEFINE_METHOD1(PyWGraph, getRelativeMotionMatrix,
                            DOC_GETRELATIVEMOTIONMATRIX)
      .PYHPP_DEFINE_METHOD1(PyWGraph, removeCollisionPairFromTransition,
                            DOC_REMOVECOLLISIONPAIRFROMTRANSITION)

      // Subgraph management
      .PYHPP_DEFINE_METHOD1(PyWGraph, createSubGraph, DOC_CREATESUBGRAPH)
      .PYHPP_DEFINE_METHOD1(PyWGraph, setTargetNodeList, DOC_SETTARGETNODELIST)

      // Display and debugging
      .PYHPP_DEFINE_METHOD1(PyWGraph, displayStateConstraints,
                            DOC_DISPLAYSTATECONSTRAINTS)
      .PYHPP_DEFINE_METHOD1(PyWGraph, displayTransitionConstraints,
                            DOC_DISPLAYTRANSITIONCONSTRAINTS)
      .PYHPP_DEFINE_METHOD1(PyWGraph, displayTransitionTargetConstraints,
                            DOC_DISPLAYTRANSITIONTARGETCONSTRAINTS)
      .PYHPP_DEFINE_METHOD1(PyWGraph, display, DOC_DISPLAY)

      // Initialization
      .PYHPP_DEFINE_METHOD1(PyWGraph, initialize, DOC_INITIALIZE)

      // Transition at parameter.
      .def("transitionAtParam", &PyWGraph::transitionAtParam,
           "Return the transition used at a given parameter on a path (static "
           "method).")
      .staticmethod("transitionAtParam")
      .def("equivalentTransition",
           static_cast<PyWEdgePtr_t (PyWGraph::*)(PyWEdgePtr_t)>(
               &PyWGraph::equivalentTransition),
           DOC_GET_EQUIVALENT_TRANSITION)
      .def("equivalentTransition",
           static_cast<void (PyWGraph::*)(PyWEdgePtr_t, PyWEdgePtr_t)>(
               &PyWGraph::equivalentTransition),
           DOC_SET_EQUIVALENT_TRANSITION);
}

}  // namespace manipulation
}  // namespace pyhpp

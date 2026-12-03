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

#ifndef PYHPP_GRAPH_HH
#define PYHPP_GRAPH_HH

#include <hpp/core/path-validation.hh>
#include <hpp/manipulation/graph/graph.hh>
#include <pyhpp/core/fwd.hh>
#include <pyhpp/manipulation/fwd.hh>

namespace pyhpp {
namespace manipulation {

typedef hpp::core::PathValidationPtr_t PathValidationPtr_t;
typedef hpp::manipulation::Configuration_t Configuration_t;
typedef hpp::manipulation::ConfigurationIn_t ConfigurationIn_t;
typedef hpp::manipulation::size_type size_type;
typedef hpp::manipulation::value_type value_type;
typedef hpp::manipulation::graph::GraphComponent GraphComponent;
typedef hpp::manipulation::graph::GraphComponentPtr_t GraphComponentPtr_t;
typedef hpp::manipulation::ProblemPtr_t ProblemPtr_t;
typedef hpp::manipulation::graph::Edge Edge;
typedef hpp::manipulation::graph::EdgePtr_t EdgePtr_t;
typedef hpp::manipulation::graph::State State;
typedef hpp::manipulation::graph::StatePtr_t StatePtr_t;
typedef hpp::manipulation::graph::GraphPtr_t GraphPtr_t;
typedef hpp::manipulation::ConstraintsAndComplements_t
    ConstraintsAndComplements_t;
typedef hpp::manipulation::ConstraintAndComplement_t ConstraintAndComplement_t;

/// Python wrapper for State
struct PyWState {
  StatePtr_t obj;
  PyWState(const StatePtr_t& object);
  std::size_t id() const;
  std::string name() const;
  boost::python::list neighborEdges();
  hpp::core::ConstraintSetPtr_t configConstraint() const;
};
typedef std::shared_ptr<PyWState> PyWStatePtr_t;

/// Python wrapper for Edge
struct PyWEdge {
  EdgePtr_t obj;
  PyWEdge(const EdgePtr_t& object);
  std::size_t id() const;
  std::string name() const;
  bool isWaypointTransition() const;
  std::size_t nbWaypoints() const;
  std::size_t weight() const;
  PyWEdge waypoint(int index) const;
  hpp::core::ConstraintSetPtr_t targetConstraint() const;
  PathValidationPtr_t pathValidation() const;
  pyhpp::core::PyWPathValidationPtr_t pyPathValidation() const;
  bool operator==(const PyWEdge& other) const;
};
typedef std::shared_ptr<PyWEdge> PyWEdgePtr_t;

/// Python wrapper for Graph
struct PyWGraph {
  typedef hpp::constraints::ImplicitPtr_t ImplicitPtr_t;
  typedef hpp::constraints::NumericalConstraints_t NumericalConstraints_t;

  std::map<std::string, std::size_t> id;

  // Member variables
  GraphPtr_t obj;
  PyWDevicePtr_t robot;
  PyWProblemPtr_t problem;

  ConstraintsAndComplements_t constraintsAndComplements;

  // Constructors
  PyWGraph(const GraphPtr_t& object);
  PyWGraph(const std::string& name, const PyWDevicePtr_t& d,
           const PyWProblemPtr_t& problem);

  // Configuration methods
  void maxIterations(size_type iterations);
  size_type maxIterations() const;
  void errorThreshold(const value_type& threshold);
  value_type errorThreshold() const;

  // Graph construction
  PyWStatePtr_t createState(const std::string& nodeName, bool waypoint,
                            int priority);
  PyWEdgePtr_t createTransition(PyWStatePtr_t nodeFrom, PyWStatePtr_t nodeTo,
                                const std::string& transitionName, int w,
                                PyWStatePtr_t isInState);
  PyWEdgePtr_t createWaypointTransition(PyWStatePtr_t nodeFrom,
                                        PyWStatePtr_t nodeTo,
                                        const std::string& edgeName, int nb,
                                        int w, PyWStatePtr_t isInState,
                                        bool automaticBuilder);
  PyWEdgePtr_t createLevelSetTransition(PyWStatePtr_t nodeFrom,
                                        PyWStatePtr_t nodeTo,
                                        const std::string& edgeName, int w,
                                        PyWStatePtr_t isInState);

  // Edge/State management
  void setContainingNode(PyWEdgePtr_t edge, PyWStatePtr_t node);
  std::string getContainingNode(PyWEdgePtr_t edge);
  void setShort(PyWEdgePtr_t edge, bool isShort);
  bool isShort(PyWEdgePtr_t edge);
  boost::python::tuple getNodesConnectedByTransition(PyWEdgePtr_t edge);
  void setWeight(PyWEdgePtr_t edge, int weight);
  size_t getWeight(PyWEdgePtr_t edge);
  void setWaypoint(PyWEdgePtr_t waypointEdge, int index, PyWEdgePtr_t edge,
                   PyWStatePtr_t state);
  void addNumericalConstraintsToGraph(
      const boost::python::list& py_constraints);
  PyWEdgePtr_t getTransition(const std::string& edgeName);
  PyWStatePtr_t getState(const std::string& stateName);

  boost::python::list getTransitions();
  boost::python::list getStates();
  boost::python::list getTransitionNames();
  boost::python::list getStateNames();

  // State queries
  std::string getStateFromConfiguration(ConfigurationIn_t input);

  // Constraint management
  void addNumericalConstraint(PyWStatePtr_t node,
                              const ImplicitPtr_t& constraint);
  void addNumericalConstraintsToState(
      PyWStatePtr_t component, const boost::python::list& py_constraints);
  void addNumericalConstraintsToTransition(
      PyWEdgePtr_t component, const boost::python::list& py_constraints);
  void addNumericalConstraintsForPath(
      PyWStatePtr_t component, const boost::python::list& py_constraints);
  void resetConstraints(PyWStatePtr_t component);
  void registerConstraints(const ImplicitPtr_t& constraint,
                           const ImplicitPtr_t& complement,
                           const ImplicitPtr_t& both);

  boost::python::tuple createPlacementConstraint(
      const std::string& name, const boost::python::list& py_surface1,
      const boost::python::list& py_surface2, const value_type& margin);
  ImplicitPtr_t createPrePlacementConstraint(
      const std::string& name, const boost::python::list& py_surface1,
      const boost::python::list& py_surface2, const value_type& width,
      const value_type& margin);
  boost::python::tuple createPlacementConstraint1(
      const std::string& name, const boost::python::list& py_surface1,
      const boost::python::list& py_surface2, const value_type& margin);
  boost::python::tuple createPlacementConstraint2(
      const std::string& name, const boost::python::list& py_surface1,
      const boost::python::list& py_surface2);
  ImplicitPtr_t createPrePlacementConstraint1(
      const std::string& name, const boost::python::list& py_surface1,
      const boost::python::list& py_surface2, const value_type& width,
      const value_type& margin);
  ImplicitPtr_t createPrePlacementConstraint2(
      const std::string& name, const boost::python::list& py_surface1,
      const boost::python::list& py_surface2, const value_type& width);

  boost::python::list createGraspConstraint(const std::string& name,
                                            const std::string& gripper,
                                            const std::string& handle);
  ImplicitPtr_t createPreGraspConstraint(const std::string& name,
                                         const std::string& gripper,
                                         const std::string& handle);
  boost::python::list getNumericalConstraintsForState(PyWStatePtr_t component);
  boost::python::list getNumericalConstraintsForEdge(PyWEdgePtr_t component);
  boost::python::list getNumericalConstraintsForGraph();

  // Configuration error checking
  boost::python::tuple getConfigErrorForState(PyWStatePtr_t component,
                                              ConfigurationIn_t input);
  boost::python::tuple getConfigErrorForTransition(PyWEdgePtr_t edge,
                                                   ConfigurationIn_t input);
  boost::python::tuple getConfigErrorForTransitionLeaf(
      const PyWEdgePtr_t& edge, ConfigurationIn_t leafConfig,
      ConfigurationIn_t config) const;
  boost::python::tuple getConfigErrorForTransitionTarget(
      const PyWEdgePtr_t& edge, ConfigurationIn_t leafConfig,
      ConfigurationIn_t config) const;

  // Level set edges
  void addLevelSetFoliation(PyWEdgePtr_t edge,
                            const boost::python::list& condNC,
                            const boost::python::list& paramNC);

  // Security margins and collision
  boost::python::list getSecurityMarginMatrixForTransition(PyWEdgePtr_t edge);
  void setSecurityMarginForTransition(PyWEdgePtr_t edge, const char* joint1,
                                      const char* joint2, double margin);
  boost::python::list getRelativeMotionMatrix(PyWEdgePtr_t edge);
  void removeCollisionPairFromTransition(PyWEdgePtr_t edge, const char* joint1,
                                         const char* joint2);

  boost::python::tuple applyStateConstraints(PyWStatePtr_t state,
                                             ConfigurationIn_t input);
  boost::python::tuple applyLeafConstraints(PyWEdgePtr_t transition,
                                            ConfigurationIn_t q_rhs,
                                            ConfigurationIn_t input);
  boost::python::tuple generateTargetConfig(PyWEdgePtr_t transition,
                                            ConfigurationIn_t q_rhs,
                                            ConfigurationIn_t input);
  // Subgraph management
  void createSubGraph(const char* subgraphName,
                      hpp::core::RoadmapPtr_t roadmap);
  void setTargetNodeList(const boost::python::list& nodes);

  // Display and debugging
  std::string displayStateConstraints(PyWStatePtr_t state);
  std::string displayTransitionConstraints(PyWEdgePtr_t edge);
  std::string displayTransitionTargetConstraints(PyWEdgePtr_t edge);
  void display(const char* filename);

  // Initialization
  void initialize();
  // Get transition at given parameter of a PathVector
  static PyWEdgePtr_t transitionAtParam(hpp::core::PathVectorPtr_t path,
                                        value_type param);
  // Equivalent transition
  PyWEdgePtr_t equivalentTransition(PyWEdgePtr_t edge);
  void equivalentTransition(PyWEdgePtr_t edge, PyWEdgePtr_t equivalent);
};
typedef std::shared_ptr<PyWGraph> PyWGraphPtr_t;

}  // namespace manipulation
}  // namespace pyhpp
#endif  // PYHPP_GRAPH_HH

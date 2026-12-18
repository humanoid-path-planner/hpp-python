//
// Copyright (c) 2026 CNRS
// Author: Paul Sardin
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

#ifndef PYHPP_CORE_PATH_VALIDATION_HH
#define PYHPP_CORE_PATH_VALIDATION_HH

#include <hpp/core/path-validation.hh>
#include <pyhpp/core/fwd.hh>

namespace pyhpp {
namespace core {

struct PathValidation {
  hpp::core::PathValidationPtr_t obj;
  hpp::core::PathValidationBuilder_t factory;
  hpp::core::value_type tolerance;

  PathValidation(const hpp::core::PathValidationPtr_t& obj)
      : obj(obj), factory(), tolerance(0) {
    if (!obj) {
      PyErr_SetString(PyExc_AttributeError,
                      "No pyhpp.core.PathValidation object.");
      boost::python::throw_error_already_set();
    }
  }

  PathValidation(const hpp::core::DevicePtr_t& robot,
                 const hpp::core::PathValidationBuilder_t& factory,
                 const hpp::core::value_type& tolerance)
      : obj(factory(robot, tolerance)), factory(factory), tolerance(tolerance) {
    if (!obj) {
      PyErr_SetString(PyExc_AttributeError,
                      "No pyhpp.core.PathValidation object.");
      boost::python::throw_error_already_set();
    }
  }

  PathValidation(const hpp::core::PathValidationPtr_t& obj,
                 const hpp::core::PathValidationBuilder_t& factory,
                 const hpp::core::value_type& tolerance)
      : obj(obj), factory(factory), tolerance(tolerance) {
    if (!obj) {
      PyErr_SetString(PyExc_AttributeError,
                      "No pyhpp.core.PathValidation object.");
      boost::python::throw_error_already_set();
    }
  }
};

}  // namespace core
}  // namespace pyhpp

#endif  // PYHPP_CORE_PATH_VALIDATION_HH

#include <pinocchio/fwd.hpp>

#include <Eigen/Dense>
#include <boost/python.hpp>
#include <ostream>
#include <pinocchio/bindings/python/spatial/se3.hpp>

#include "module.h"

// NumPy 2.x compatibility: eigenpy was built against NumPy 1.x and only
// exports EIGENPY_ARRAY_API but not EIGENPY_ARRAY_APIPyArray_RUNTIME_VERSION
// which NumPy 2.x headers require. Define it here so placo.so links correctly.
extern "C" {
__attribute__((visibility("default"))) int EIGENPY_ARRAY_APIPyArray_RUNTIME_VERSION = 0;
}

BOOST_PYTHON_MODULE(placo)
{
  // Ensure pinocchio is imported before exposing the module
  boost::python::import("pinocchio");

  using namespace boost::python;

  exposeEigen();
  exposeTools();
  exposeDynamics();
  exposeFootsteps();
  exposeProblem();
  exposeRobotWrapper();
  exposeParameters();
  exposeKinematics();
  exposeWalkPatternGenerator();
}
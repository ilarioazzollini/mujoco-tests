//! Python bindings for the controller crate. Keep the control logic there.

use controller::Pose;
use numpy::PyReadonlyArray1;
use pyo3::prelude::*;

#[pymodule]
mod tb3_controller {
    use super::*;

    /// Drives the robot to a goal point.
    #[pyclass]
    struct Controller(controller::Controller);

    #[pymethods]
    impl Controller {
        #[new]
        fn new(goal: (f64, f64)) -> Self {
            Self(controller::Controller::new(goal))
        }

        /// Return the next (linear, angular) speed for a pose (x, y, heading) and lidar scan.
        fn update(
            &mut self,
            pose: (f64, f64, f64),
            scan: PyReadonlyArray1<f64>,
        ) -> PyResult<(f64, f64)> {
            let (x, y, heading) = pose;
            let command = self.0.update(Pose { x, y, heading }, scan.as_slice()?);
            Ok((command.linear, command.angular))
        }
    }
}

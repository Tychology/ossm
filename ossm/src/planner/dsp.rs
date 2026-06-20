use crate::planner::LinearPlanner;

use super::{Planner, PlannerOutput};
use biquad::{frequency::*, DirectForm1, Coefficients, Type, Biquad};

pub struct DspPlanner {
    linear_planner: LinearPlanner,
    moving: bool,
    smoothing: f64,
    position: f64,
    position_m1: f64,
    position_m2: f64,
    target: f64,
    fs: f64,
    biquad: DirectForm1<f64>,
    
}

impl DspPlanner {
    pub fn new(max_velocity: f64, max_jerk: f64, smoothing: f64, timestep_secs: f64) -> Self {
        let fs = 1.0/timestep_secs;
        let fnyq = fs / 2.0;
        let attenuation_nyq: f64 = 1./8.;
        let fc_max : f64 = fnyq/(1.0/attenuation_nyq.powf(2.0)-1.0).powf(0.25);
        let f0 = fc_max * smoothing;

        let coefficients = Coefficients::from_params(Type::LowPass, fs.hz(), f0.hz(), 0.5).expect("Params should not error!");
        Self {
            linear_planner: LinearPlanner::new(max_velocity, timestep_secs),
            moving: false,
            smoothing,
            position: 0.,
            position_m1: 0.,
            position_m2: 0.,
            target: 0.,
            fs,
            biquad: DirectForm1::new(coefficients),
        }
    }
}

impl Planner for DspPlanner {
    fn set_position(&mut self, position: f64) {
        self.position = position;
        self.position_m1 = 0.;
        self.position_m2 = 0.;
        self.biquad.reset_state();
        self.linear_planner.set_position(position);
    }

    fn set_target(&mut self, position: f64, velocity_fraction: f64) {
        self.target = position;
        self.linear_planner.set_target(position, velocity_fraction);
        self.moving = true;
    }

    fn tick(&mut self) -> PlannerOutput {
        let linear_output = self.linear_planner.tick();

        self.position_m2  = self.position_m1;
        self.position_m1  = self.position;

        self.position = self.biquad.run(linear_output.position);
        
        PlannerOutput {
            position: self.position,
            velocity: self.position - self.position_m1,
            acceleration: self.position - 2.*self.position_m1 + self.position_m2,
            finished: !self.linear_planner.is_moving(),
        }
    }

    fn is_moving(&self) -> bool {
        self.linear_planner.is_moving()
    }

    fn position(&self) -> f64 {
        self.position
    }
}

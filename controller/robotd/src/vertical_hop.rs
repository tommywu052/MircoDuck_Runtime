
#[path = "p15_hop_kernel.rs"]
mod kernel;
include!("p15_hop_constants.rs");

pub fn enabled() -> bool {
    static ENABLED: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ENABLED.get_or_init(|| std::env::var_os("DUCK1_VERTICAL_HOP").as_deref() == Some(std::ffi::OsStr::new("1")))
}

pub struct Trial {
    kernel: Option<kernel::HopKernel>,
    anchor: [f64; 14],
    ticks: u16,
}

fn remove_jaw(angles: [f64; 15]) -> [f64; 14] {
    std::array::from_fn(|i| angles[if i < 9 { i } else { i+1 }])
}

impl Trial {
    pub fn new(stand: [f64;15]) -> Self {
        Self {kernel:None,anchor:remove_jaw(stand),ticks:0}
    }
    pub fn complete(&self) -> bool { self.ticks >= 140 }
    pub fn step(&mut self, stand: [f64;15], imu: &duck_control::ImuData) -> Option<([f64;15],u16)> {
        let [w,x,y,z]=imu.quat;
        let rot=[
            1.-2.*(y*y+z*z), 2.*(x*y-w*z), 2.*(x*z+w*y),
            2.*(x*y+w*z), 1.-2.*(x*x+z*z), 2.*(y*z-w*x),
            2.*(x*z-w*y), 2.*(y*z+w*x), 1.-2.*(x*x+y*y),
        ];
        let kernel=self.kernel.get_or_insert_with(|| kernel::HopKernel::new(
            PARAMS,HEADING,GRID,TABLE,1.01,self.anchor,rot));
        let (targets,gain)=kernel.step(f64::from(self.ticks)*0.02,remove_jaw(stand),rot,imu.gyro);
        self.ticks+=1;
        if targets.iter().any(|x| !x.is_finite()) {return None;}
        Some((std::array::from_fn(|i| if i==9 {stand[9]} else {targets[if i<9 {i} else {i-1}]}),gain))
    }
}

//! teleop_ackermann: the joystick as an Ackermann driver (1 Dec; Ben: "ackermann all the way
//! down"), a challenger to stock teleop_twist_joy. teleop.launch.py joy_teleop:=ackermann
//! starts it under teleop_twist_joy's node name, in the namespace /drivers/joy.
//!
//! Subscribes  joy        sensor_msgs/Joy (remapped to /drivers/joy/joy_checked: only what
//!                        joy_alive passes)
//! Publishes   cmd_vel    geometry_msgs/TwistStamped (/drivers/joy/cmd_vel, twist_mux priority
//!                        100): for each Joy message while the deadman is held, speed = the
//!                        stick x scale_linear.x (scale_linear_turbo.x with the turbo button
//!                        held too), turn rate = speed x tan(angle) / wheelbase. Released: one
//!                        zero, then nothing (as teleop_twist_joy)
//!             car_cmd    ackermann_msgs/AckermannDriveStamped (/drivers/joy/car_cmd): beside
//!                        each twist, the same stamp and speed, and the steering angle itself:
//!                        the stick x max_steering_angle, at any speed (the wheels turn at a
//!                        standstill). The release's zero keeps the last angle. ego steers by
//!                        it only while twist_mux passes its twin (ego.launch.py
//!                        car_command:=true)
//! Parameters  teleop_twist_joy.yaml's: publish_stamped_twist (true only), frame,
//!             require_enable_button (true only), enable_button (0 or more),
//!             enable_turbo_button (-1: none), axis_linear.x, scale_linear.x,
//!             scale_linear_turbo.x, axis_angular.yaw (-1: none), scale_angular.yaw (read,
//!             not used: the stick is an angle), inverted_reverse.
//!             vehicle.yaml's, from the launch file: max_steering_angle (rad), wheelbase (m)
//!
//! The rules are the joy-teleop-core crate (no ROS).

use std::any::Any;
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::Duration;

use anyhow::{bail, Context as _, Result};
use joy_teleop_core::{JoyTeleop, Settings};
use rclrs::*;
use ros_env::ackermann_msgs::msg::AckermannDriveStamped;
use ros_env::geometry_msgs::msg::TwistStamped;
use ros_env::sensor_msgs::msg::Joy;
use ros_env::std_msgs::msg::Header;

/// How often a failed publish may be logged.
const WARN_EVERY: Duration = Duration::from_secs(2);

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("teleop_twist_joy_node")?;
    let _keep = start(&node)?;
    let commands = Arc::clone(executor.commands());
    ctrlc::set_handler(move || commands.halt_spinning())?;
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}

/// The node's parameters, declared read-only; their handles kept alive.
struct Params<'a> {
    node: &'a Node,
    keep: Vec<Box<dyn Any>>,
}

impl Params<'_> {
    fn value(&mut self, name: &str, default: ParameterValue) -> Result<ParameterValue> {
        let p = self
            .node
            .declare_parameter::<ParameterValue>(name)
            .default(default)
            .read_only()
            .with_context(|| format!("parameter {name}"))?;
        let value = p.get();
        self.keep.push(Box::new(p));
        Ok(value)
    }

    /// A number, float or whole.
    fn number(&mut self, name: &str, default: f64) -> Result<f64> {
        match self.value(name, ParameterValue::Double(default))? {
            ParameterValue::Double(v) => Ok(v),
            ParameterValue::Integer(v) => Ok(v as f64),
            other => bail!("{name}:={other:?}: not a number"),
        }
    }

    /// A button or axis number; None for a negative one (teleop_twist_joy's -1: none).
    fn index(&mut self, name: &str, default: i64) -> Result<Option<usize>> {
        match self.value(name, ParameterValue::Integer(default))? {
            ParameterValue::Integer(v) => Ok(usize::try_from(v).ok()),
            other => bail!("{name}:={other:?}: not a whole number"),
        }
    }

    fn flag(&mut self, name: &str, default: bool) -> Result<bool> {
        match self.value(name, ParameterValue::Bool(default))? {
            ParameterValue::Bool(v) => Ok(v),
            other => bail!("{name}:={other:?}: true or false"),
        }
    }

    fn text(&mut self, name: &str, default: &str) -> Result<String> {
        match self.value(name, ParameterValue::String(default.into()))? {
            ParameterValue::String(v) => Ok(v.to_string()),
            other => bail!("{name}:={other:?}: not text"),
        }
    }
}

struct Teleop {
    teleop: JoyTeleop,
    frame_id: String,
    clock: Clock,
    logger: Logger,
    twist: Publisher<TwistStamped>,
    car: Publisher<AckermannDriveStamped>,
}

impl Teleop {
    fn on_joy(&mut self, msg: &Joy) {
        let Some(cmd) = self.teleop.on_joy(&msg.axes, &msg.buttons) else {
            return;
        };
        // One stamp for both: ego pairs the car command with its twin twist by it.
        let header = Header {
            stamp: self.clock.now().to_ros_msg().unwrap_or_default(),
            frame_id: self.frame_id.clone(),
        };
        let mut car = AckermannDriveStamped {
            header: header.clone(),
            ..AckermannDriveStamped::default()
        };
        car.drive.speed = cmd.v as f32;
        car.drive.steering_angle = cmd.angle as f32;
        if let Err(e) = self.car.publish(car) {
            log_warn!(self.logger.throttle(WARN_EVERY), "car_cmd: {e}");
        }
        let mut twist = TwistStamped {
            header,
            ..TwistStamped::default()
        };
        twist.twist.linear.x = cmd.v;
        twist.twist.angular.z = cmd.w;
        if let Err(e) = self.twist.publish(twist) {
            log_warn!(self.logger.throttle(WARN_EVERY), "cmd_vel: {e}");
        }
    }
}

fn lock(t: &Mutex<Teleop>) -> MutexGuard<'_, Teleop> {
    t.lock().unwrap_or_else(std::sync::PoisonError::into_inner)
}

fn start(node: &Node) -> Result<Vec<Box<dyn Any>>> {
    let mut p = Params {
        node,
        keep: Vec::new(),
    };
    // teleop_twist_joy's own defaults, so its YAML means the same here.
    if !p.flag("publish_stamped_twist", false)? {
        bail!(
            "publish_stamped_twist must be true: the car command pairs with its twist by the stamp"
        );
    }
    let frame_id = p.text("frame", "teleop_twist_joy")?;
    if !p.flag("require_enable_button", true)? {
        bail!("require_enable_button must be true: a person holds the deadman to drive");
    }
    let Some(enable_button) = p.index("enable_button", 5)? else {
        bail!("enable_button must be a button number (0 or more): the deadman is required");
    };
    let max_steering_angle = p.number("max_steering_angle", f64::NAN)?;
    let wheelbase = p.number("wheelbase", f64::NAN)?;
    if max_steering_angle.is_nan() || wheelbase.is_nan() {
        bail!(
            "max_steering_angle and wheelbase: none given (teleop.launch.py passes vehicle.yaml's)"
        );
    }
    let settings = Settings {
        enable_button,
        turbo_button: p.index("enable_turbo_button", -1)?,
        speed_axis: p.index("axis_linear.x", 5)?,
        speed_scale: p.number("scale_linear.x", 0.5)?,
        turbo_speed_scale: p.number("scale_linear_turbo.x", 1.0)?,
        steering_axis: p.index("axis_angular.yaw", 2)?,
        inverted_reverse: p.flag("inverted_reverse", false)?,
        max_steering_angle,
        wheelbase,
    };
    // Declared so teleop_twist_joy.yaml's value is accepted; the stick is an angle here.
    let rate_scale = p.number("scale_angular.yaw", 0.5)?;
    let teleop = JoyTeleop::new(settings)?;
    log_info!(
        node.logger(),
        "deadman button {enable_button}; speed axis {:?} at {} m/s; steering axis {:?} at {} rad \
         (the wheels' angle, not scale_angular.yaw's {rate_scale} rad/s); car command on car_cmd",
        settings.speed_axis,
        settings.speed_scale,
        settings.steering_axis,
        settings.max_steering_angle,
    );
    let mut keep = p.keep;
    let teleop = Arc::new(Mutex::new(Teleop {
        teleop,
        frame_id,
        clock: node.get_clock(),
        logger: node.logger().clone(),
        twist: node.create_publisher("cmd_vel")?,
        car: node.create_publisher("car_cmd")?,
    }));
    let t = Arc::clone(&teleop);
    keep.push(Box::new(
        node.create_subscription("joy", move |msg: Joy| lock(&t).on_joy(&msg))?,
    ));
    keep.push(Box::new(teleop));
    Ok(keep)
}

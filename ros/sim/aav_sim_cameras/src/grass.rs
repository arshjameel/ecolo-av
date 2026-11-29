//! Grass blades on the world's grass (`graphics:=pretty`, TODO 280), drawn by GEMI's
//! [bevy_grass](https://github.com/GEMI/bevy-grass) (MIT, Bevy 0.20).
//!
//! | Part | Where |
//! |---|---|
//! | where blades grow: grass on top, nothing over it | `camera_core::lawn` (no engine, tested) |
//! | the blades: built near each camera on the GPU every picture, denser near, thinner far, none past [`RADIUS`] | bevy_grass's compute shaders |
//! | the wind: a gentle sway | bevy_grass's wind, on the pictures' own clock ([`Clock`]) |
//!
//! bevy_grass grows blades up Bevy's +y; our world has z up, so the scene hangs under a
//! root turned by [`ros_to_bevy`] and only the field sits in Bevy's own axes.
//! The pictures' clock is the sim time they're stamped with, not the wall clock, so a
//! picture of the same pose at the same time is the same picture, run after run.

use std::time::Duration;

use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use bevy_grass::prelude::*;
use camera_core::{Grass, Lawn, Season, SimWorld};

use crate::RenderError;

/// How far from each camera blades are drawn, m: past it the grass is its grain.
pub const RADIUS: f32 = 80.0;
/// The car's cameras with [`Grass::Light`]: a third of the blades, out to 40 m.
const LIGHT_DENSITY: f32 = 0.35;
const LIGHT_RADIUS: f32 = 40.0;

/// The campus's grass: bevy_grass's lawn, a little longer (8 to 18 cm) and sparser (60 a
/// square metre, so a camera's 600,000 blades reach its edge), in the ground picture's
/// greens (`tools/campus_world.py` `grass`), so the blades melt into it far off.
fn campus_lawn() -> GrassStyle {
    GrassStyle {
        blade: GrassBlade {
            height: Vec2::new(0.08, 0.18),
            width: 0.012,
            root_color: Color::srgb(0.14, 0.26, 0.08),
            tip_color: Color::srgb(0.40, 0.58, 0.22),
            root_occlusion: 0.3,
            ..GrassStyle::LAWN.blade
        },
        density: 60.0,
        ..GrassStyle::LAWN
    }
}

/// ROS's axes (z up) in Bevy's (y up): x stays, z goes up, y goes into the screen's -z.
#[must_use]
pub fn ros_to_bevy() -> Quat {
    Quat::from_rotation_x(-std::f32::consts::FRAC_PI_2)
}

/// bevy_grass's plugins, for the app's start.
pub(crate) fn plugins() -> impl PluginGroup {
    GrassPlugins
        .set(GrassPlugin {
            settings: GrassSettings {
                radius: RADIUS,
                ..GrassSettings::HIGH
            },
            ..default()
        })
        // Our own grain carries the grass past the last blade.
        .build()
        .disable::<FarGrassPlugin>()
}

/// The wind and the clock, once at the start: a gentle breeze, and time that moves only
/// when a picture says so.
pub(crate) fn start(app: &mut App) {
    app.insert_resource(GrassWind {
        strength: 0.35,
        ..GrassWind::BREEZE
    });
    app.insert_resource(TimeUpdateStrategy::ManualDuration(Duration::ZERO));
    // A jump of a minute (a sim restarted, a pose from far on) still moves the wind by
    // all of it: the same stamp, the same wind.
    app.world_mut()
        .resource_mut::<Time<Virtual>>()
        .set_max_delta(Duration::from_secs(3600));
}

/// The pictures' clock: the sim time of the last picture.
#[derive(Debug, Default)]
pub(crate) struct Clock {
    at: Duration,
}

impl Clock {
    /// Before a picture stamped `stamp`: Bevy's next step moves time on to it.
    pub(crate) fn step_to(&mut self, ecs: &mut World, stamp: Duration) {
        let delta = stamp.saturating_sub(self.at);
        self.at = self.at.max(stamp);
        ecs.insert_resource(TimeUpdateStrategy::ManualDuration(delta));
    }

    /// After the step that drew it: still time while the copies come back.
    pub(crate) fn hold(ecs: &mut World) {
        ecs.insert_resource(TimeUpdateStrategy::ManualDuration(Duration::ZERO));
    }
}

/// Christmas's grass: bevy_grass's frosted meadow, shorter (6 to 16 cm, poking through the
/// snow) and half as many as [`campus_lawn`].
fn frosted_lawn() -> GrassStyle {
    GrassStyle {
        blade: GrassBlade {
            height: Vec2::new(0.06, 0.16),
            width: 0.012,
            ..GrassStyle::FROSTED_MEADOW.blade
        },
        density: 30.0,
        species: std::borrow::Cow::Borrowed(&[]),
        ..GrassStyle::FROSTED_MEADOW
    }
}

/// The field over the world's grass, or none when it has none: frosted at Christmas.
pub(crate) fn spawn_field(
    ecs: &mut World,
    world: &SimWorld,
    season: Season,
) -> Result<Option<Entity>, RenderError> {
    let Some(lawn) = Lawn::of(world).map_err(|e| RenderError::Mesh(e.to_string()))? else {
        return Ok(None);
    };
    let [w, h] = lawn.size();
    let [cx, cy] = lawn.centre();
    let cell = lawn.cell as f32;
    // A field's point is (x, z) from its middle, in Bevy's axes: map x, and map -y.
    let at = |p: Vec2| lawn.height_at(cx + f64::from(p.x), cy - f64::from(p.y));
    let field = {
        let mut styles = ecs.resource_mut::<Assets<GrassStyle>>();
        let style = match season {
            Season::None => campus_lawn(),
            Season::Christmas => frosted_lawn(),
        };
        GrassField::new(Vec2::new(w as f32, h as f32), style, &mut styles)
    };
    let field = {
        let mut images = ecs.resource_mut::<Assets<Image>>();
        field
            .with_ground_from_fn(&mut images, cell, |p| at(p).unwrap_or(f32::NAN))
            .with_density_from_fn(
                &mut images,
                cell,
                |p| {
                    if at(p).is_some() {
                        1.0
                    } else {
                        0.0
                    }
                },
            )
    };
    let id = ecs
        .spawn((
            field,
            Transform::from_xyz(cx as f32, 0.0, -cy as f32),
            Name::new("grass blades"),
        ))
        .id();
    Ok(Some(id))
}

/// A camera's share of the blades: the car's cameras lighter with [`Grass::Light`].
pub(crate) fn for_camera(grass: Grass, sees_car: bool) -> Option<GrassCamera> {
    (grass == Grass::Light && !sees_car).then(|| GrassCamera {
        radius: Some(LIGHT_RADIUS),
        density_scale: Some(LIGHT_DENSITY),
        ..default()
    })
}

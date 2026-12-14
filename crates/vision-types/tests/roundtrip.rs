//! Serializing then deserializing gives back exactly the value: `deserialize(serialize(x)) == x`, and serializing again
//! gives the same text (which `==` alone would miss for `-0.0`). Any finite values, valid or not, since round trips
//! don't depend on validity. Stations go through JSON and TOML (`config/station.toml`); the rest through JSON.

mod common;

use common::{any_frame, any_freshness, any_model, any_pose, any_source, any_stamped, any_station, config};
use proptest::prelude::*;
use serde::Serialize;
use serde::de::DeserializeOwned;
use vision_types::{Commanded, Estimated, Measured, Planned, Simulated};

fn through_json<T: Serialize + DeserializeOwned + PartialEq + std::fmt::Debug>(x: &T) -> Result<(), TestCaseError> {
    let text = serde_json::to_string(x)?;
    let back: T = serde_json::from_str(&text)?;
    prop_assert_eq!(&back, x, "JSON: {}", text);
    prop_assert_eq!(serde_json::to_string(&back)?, text);
    Ok(())
}

fn through_toml<T: Serialize + DeserializeOwned + PartialEq + std::fmt::Debug>(x: &T) -> Result<(), TestCaseError> {
    let text = toml::to_string(x)?;
    let back: T = toml::from_str(&text)?;
    prop_assert_eq!(&back, x, "TOML:\n{}", text);
    prop_assert_eq!(toml::to_string(&back)?, text);
    Ok(())
}

proptest! {
    #![proptest_config(config())]

    #[test]
    fn station_through_json(s in any_station()) {
        through_json(&s)?;
    }

    #[test]
    fn station_through_toml(s in any_station()) {
        through_toml(&s)?;
    }

    #[test]
    fn pose_frame_model_source_freshness_through_json(
        pose in any_pose(), frame in any_frame(), model in any_model(), source in any_source(),
        freshness in any_freshness(),
    ) {
        through_json(&pose)?;
        through_json(&frame)?;
        through_json(&model)?;
        through_json(&source)?;
        through_json(&freshness)?;
    }

    #[test]
    fn stamped_through_json(
        m in any_stamped::<Measured>(), s in any_stamped::<Simulated>(), c in any_stamped::<Commanded>(),
        p in any_stamped::<Planned>(), e in any_stamped::<Estimated>(),
    ) {
        through_json(&m)?;
        through_json(&s)?;
        through_json(&c)?;
        through_json(&p)?;
        through_json(&e)?;
    }
}

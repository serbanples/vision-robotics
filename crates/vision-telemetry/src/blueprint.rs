//! The viewer's layout, built with the SDK's blueprint API.

use rerun::blueprint::components::PanelState;
use rerun::blueprint::{
    Blueprint, ContainerLike, Horizontal, SelectionPanel, Spatial3DView, Tabs, TextLogView, TimeSeriesView, Vertical,
};
use vision_types::StationDef;

/// The "Station" view's contents: the world without the collision proxies.
pub const STATION_VIEW: [&str; 2] = ["+ /world/**", "- /world/**/proxies/**"];
/// The "Collision proxies" view's contents: the whole world.
pub const PROXIES_VIEW: [&str; 1] = ["+ /world/**"];

/// The layout: the station in 3D (two tabs: without and with the proxies), then a time series per arm and the events.
pub fn blueprint(def: &StationDef) -> Blueprint {
    let world: ContainerLike = Tabs::new([
        Spatial3DView::new("Station").with_origin("/").with_contents(STATION_VIEW).into(),
        Spatial3DView::new("Collision proxies").with_origin("/").with_contents(PROXIES_VIEW).into(),
    ])
    .into();
    let mut side: Vec<ContainerLike> = def
        .arms
        .iter()
        .map(|a| {
            TimeSeriesView::new(format!("{} joints", a.id.as_str()))
                .with_origin(format!("/plots/{}", a.id.as_str()))
                .into()
        })
        .collect();
    side.push(TextLogView::new("Events").with_origin("/events").into());
    Blueprint::new(Horizontal::new([world, Vertical::new(side).into()]).with_column_shares([2.0, 1.0]))
        .with_selection_panel(SelectionPanel::from_state(PanelState::Expanded))
}

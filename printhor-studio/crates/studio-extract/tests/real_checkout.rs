//! Smoke test against the printhor checkout enclosing the studio (skipped when there is none, e.g.
//! the crate built on its own): the catalog extracts, every curated profile resolves, and the key
//! defaults of an SKR Mini E3 V3 FDM printer match the sources.

use studio_core::catalog::{Catalog, FIRMWARE_CRATE, ParamValue};
use studio_core::features::resolve;
use studio_extract::{Options, default_printhor_dir, extract};

fn catalog() -> Option<Catalog> {
    let dir = default_printhor_dir()?;
    Some(extract(&Options::for_checkout(&dir)).expect("the checkout extracts"))
}

/// A board as an FDM printer, the way the studio composes it (its first profile plus the purpose)
fn fdm(catalog: &Catalog, board: &str) -> studio_core::BuildSpec {
    let profile = &catalog.board(board).expect("board").profiles[0].id;
    let mut spec = studio_core::BuildSpec::new(board, profile);
    spec.set_purpose(catalog, studio_core::machine::Purpose::Fdm);
    spec
}

fn scalar_default(catalog: &Catalog, board: &str, param: &str) -> Option<ParamValue> {
    let spec = fdm(catalog, board);
    let r = spec.resolve(catalog).expect("resolves");
    catalog.param(param).expect("param").effective_default(r.board, &r.features)
}

#[test]
fn skr_mini_e3_v3_fdm_printer_defaults() {
    let Some(catalog) = catalog() else {
        eprintln!("no printhor checkout: skipped");
        return;
    };
    let get = |p: &str| scalar_default(&catalog, "skr_mini_e3_v3", p);
    assert_eq!(get("STEP_PLANNER_CLOCK_FREQUENCY"), Some(ParamValue::Scalar("40000".into())));
    assert_eq!(get("MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY"), Some(ParamValue::Scalar("125".into())));
    assert_eq!(get("U_SEGMENT_QUEUE_SIZE"), Some(ParamValue::Scalar("16".into())));
    // The cartesian branch (the usual kinematics of a printer)
    let Some(ParamValue::Vector(speed)) = get("DEFAULT_MAX_SPEED_PS") else { panic!("a vector default") };
    assert_eq!(speed.get("x").map(String::as_str), Some("500.0"));
    assert_eq!(speed.get("z").map(String::as_str), Some("100.0"));
    // The pull-up is the board's (its schematic: R17, 4.7 kΩ): `[env]` of the checkout leaves it
    assert_eq!(get("HOT_END_THERM_PULL_UP_RESISTANCE"), Some(ParamValue::Scalar("4700.0".into())));
    assert_eq!(get("HOT_BED_THERM_PULL_UP_RESISTANCE"), Some(ParamValue::Scalar("4700.0".into())));
    assert_eq!(
        scalar_default(&catalog, "mks_robin_nano_v1_2", "HOT_END_THERM_PULL_UP_RESISTANCE"),
        Some(ParamValue::Scalar("4700.0".into()))
    );
}

/// The Odyssey: the frame of the SKR Mini E3 (a P3Steel), with the timing measured on the board, on the
/// step engine (its step ticker makes a step per edge, only for the TMC2209 over UART)
#[test]
fn odyssey_fdm_printer_defaults() {
    use studio_core::validate::{Severity, validate};
    let Some(catalog) = catalog() else { return };
    let get = |p: &str| scalar_default(&catalog, "odyssey_stm32mp135d", p);
    assert_eq!(get("STEP_PLANNER_CLOCK_FREQUENCY"), Some(ParamValue::Scalar("200000".into())));
    assert_eq!(get("MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY"), Some(ParamValue::Scalar("250".into())));
    for param in ["DEFAULT_UNITS_PER_WU", "DEFAULT_MICRO_STEPS_PER_AXIS", "DEFAULT_WORLD_SIZE_FU"] {
        assert_eq!(get(param), scalar_default(&catalog, "skr_mini_e3_v3", param), "{param}");
    }
    let spec = fdm(&catalog, "odyssey_stm32mp135d");
    let r = spec.resolve(&catalog).expect("resolves");
    assert!(r.has_feature("step-engine-dma") && r.has_feature("sd-card-uses-sdio") && !r.has_feature("with-spi"));
    assert!(r.has_feature("with-trinamic"));
    let issues: Vec<_> = validate(&catalog, &spec).into_iter().filter(|i| i.severity != Severity::Info).collect();
    assert!(issues.is_empty(), "{issues:#?}");
}

#[test]
fn every_profile_resolves_with_one_definition_of_the_timing_params() {
    let Some(catalog) = catalog() else { return };
    assert!(catalog.boards.len() >= 6);
    assert!(catalog.features.len() > 50);
    for board in &catalog.boards {
        for profile in &board.profiles {
            let resolved = resolve(&catalog.crates, FIRMWARE_CRATE, &profile.features).expect("resolves");
            assert!(resolved.is_crate_enabled(&board.crate_name), "{}/{}", board.id, profile.id);
            // A preset without the motion stack (the board alone) has no motion timing
            if !resolved.has(FIRMWARE_CRATE, "with-motion") {
                continue;
            }
            for name in ["STEP_PLANNER_CLOCK_FREQUENCY", "MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY", "SEGMENT_QUEUE_SIZE"] {
                let param = catalog.param(name).expect("param");
                let active = param.active_definitions(board, &resolved);
                let in_board: Vec<_> = active.iter().filter(|d| d.krate == board.crate_name).collect();
                assert_eq!(in_board.len(), 1, "{}/{}: {name}: {:?}", board.id, profile.id, active);
            }
        }
    }
}

/// Every build-time parameter of the checkout can be set: `const_env` replaces only a literal, so an
/// env item computed from an expression fails every build that sets it (Studio sets each parameter
/// it knows a value of: `VOLUMETRIC_EXTRUDER_LIMIT_MAX`'s computed default broke every build with
/// volumetric extrusion). A placeholder of a board template (`todo!`) is filled in the source
#[test]
fn every_build_time_parameter_can_be_set() {
    let Some(catalog) = catalog() else { return };
    let unreplaceable: Vec<&String> = catalog.warnings.iter().filter(|w| w.contains("const_env can not replace")).collect();
    assert!(unreplaceable.is_empty(), "{unreplaceable:#?}");
    // Their defaults are literals (the computed ones left to the firmware by a sentinel)
    assert_eq!(scalar_default(&catalog, "skr_mini_e3_v3", "VOLUMETRIC_EXTRUDER_LIMIT_MAX"), Some(ParamValue::Scalar("0".into())));
    for (board, param) in [("skr_pico_v1", "Z_ENDSTOP_ON_PROBE_PORT"), ("skr_pico_v1", "MAX_EXPECTED_STATIC_ALLOC_BYTES")] {
        let Some(ParamValue::Scalar(text)) = scalar_default(&catalog, board, param) else { panic!("{board}: {param} has no default") };
        assert!(text == "true" || text == "false" || text.parse::<u64>().is_ok(), "{board}: {param} = {text}");
    }
}

#[test]
fn the_catalog_round_trips_as_json() {
    let Some(catalog) = catalog() else { return };
    let json = catalog.to_json().unwrap();
    assert_eq!(Catalog::from_json(&json).unwrap(), catalog);
}

#[test]
fn console_ports_and_board_identity() {
    use studio_core::console::{ConsolePort, console_ports};
    let Some(catalog) = catalog() else { return };
    let ports = |board: &str, profile: &str| {
        let mut spec = studio_core::BuildSpec::new(board, profile);
        spec.set_feature(&catalog, "with-serial-usb", true);
        let r = spec.resolve(&catalog).unwrap();
        console_ports(&r).iter().map(ConsolePort::label).collect::<Vec<_>>()
    };
    let skr = ports("skr_mini_e3_v3", "skr_mini_e3_v3");
    assert_eq!(skr.first().map(String::as_str), Some("USB"), "{skr:?}");
    let nucleo = ports("nucleo64_l476rg", "nucleo64-l476rg");
    assert!(nucleo.len() == 1 && nucleo[0].starts_with("Serial port 1"), "{nucleo:?}");
    for board in &catalog.boards {
        assert!(board.machine_board.is_some(), "{}", board.id);
        let rp2040 = board.mcu == "RP2040";
        assert_eq!(board.usb.is_some_and(|u| u.reset_interface), rp2040, "{}", board.id);
    }
}

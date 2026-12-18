//! What the unit tests share: the catalog of this checkout and feature tables

use crate::catalog::{Catalog, CrateFeatures};

/// The catalog of this checkout (`catalog/catalog.json`: the boards and parameters are real ones)
pub(crate) fn real_catalog() -> Catalog {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../catalog/catalog.json");
    Catalog::from_json(&std::fs::read_to_string(path).expect("catalog.json")).expect("a valid catalog")
}

/// The features of a crate: (feature, its entries), and its optional dependencies
pub(crate) fn table(features: &[(&str, &[&str])], optional: &[&str]) -> CrateFeatures {
    CrateFeatures {
        features: features.iter().map(|(name, entries)| (name.to_string(), entries.iter().map(|e| e.to_string()).collect())).collect(),
        optional_deps: optional.iter().map(|s| s.to_string()).collect(),
        defaults: Default::default(),
    }
}

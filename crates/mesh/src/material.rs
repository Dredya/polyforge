//! Physically based material, the subset of Blender's Principled BSDF that glTF carries.

use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Material {
    pub name: String,
    /// Linear RGBA; alpha below 1 means transparent.
    pub base_color: [f64; 4],
    pub metallic: f64,
    pub roughness: f64,
    /// Linear RGB emitted light colour.
    pub emission: [f64; 3],
    pub emission_strength: f64,
}

impl Default for Material {
    fn default() -> Self {
        // Blender's default material: light grey, rough dielectric.
        Material {
            name: "Material".into(),
            base_color: [0.8, 0.8, 0.8, 1.0],
            metallic: 0.0,
            roughness: 0.5,
            emission: [0.0; 3],
            emission_strength: 0.0,
        }
    }
}

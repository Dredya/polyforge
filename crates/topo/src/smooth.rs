//! Laplacian vertex smoothing.

use polyforge_mesh::{Mesh, Sel, Topology, V3};

use crate::Result;
use crate::util::verts_arg;

/// Laplacian smoothing of vertex positions (each moves `factor` of the way to the mean of its
/// neighbours, per iteration); boundary vertices stay where they are.
pub fn smooth_verts(m: &mut Mesh, verts: &[usize], factor: f64, iterations: usize) -> Result<Sel> {
    let verts = verts_arg(m, verts, "smooth")?;
    if !factor.is_finite() || factor.abs() > 10.0 {
        return Err(format!("factor must be between -10 and 10 (got {factor}); 0.5 is typical"));
    }
    if iterations > 10_000 {
        return Err(format!("iterations must be at most 10000 (got {iterations})"));
    }
    let t = Topology::new(m);
    // Boundary vertices keep still (no neighbours to average), so open edges keep their shape.
    let nbrs: Vec<Vec<usize>> = verts
        .iter()
        .map(|&v| {
            let es = &t.vert_edges[v];
            if es.iter().any(|&e| t.is_boundary(e)) { vec![] } else { es.iter().map(|&e| t.other_vert(e, v)).collect() }
        })
        .collect();
    for _ in 0..iterations {
        let next: Vec<V3> = verts
            .iter()
            .zip(&nbrs)
            .map(|(&v, ns)| {
                let p = m.verts[v];
                if ns.is_empty() { p } else { p + (ns.iter().map(|&n| m.verts[n]).sum::<V3>() / ns.len() as f64 - p) * factor }
            })
            .collect();
        verts.iter().zip(next).for_each(|(&v, p)| m.verts[v] = p);
    }
    Ok(Sel::from_verts(m, verts))
}

#[cfg(test)]
mod tests {
    use polyforge_mesh::prim;

    use super::*;
    use crate::util::testing::vert_at;

    #[test]
    fn a_bump_spreads_like_blender() {
        let mut m = prim::grid(4, 4, 2.0);
        let c = vert_at(&m, V3::ZERO);
        m.verts[c].z = 1.0;
        let all: Vec<usize> = (0..m.verts.len()).collect();
        smooth_verts(&mut m, &all, 0.5, 1).unwrap();
        m.validate().unwrap();
        // Blender: the bump drops to 0.5 and its four neighbours rise to 0.125.
        assert!((m.verts[c].z - 0.5).abs() < 1e-12);
        assert!((m.verts[vert_at(&m, V3::new(0.5, 0.0, 0.125))].z - 0.125).abs() < 1e-12);
    }

    #[test]
    fn boundary_vertices_keep_still() {
        let mut m = prim::grid(4, 4, 2.0);
        let (side, inner) = (vert_at(&m, V3::new(1.0, 0.5, 0.0)), vert_at(&m, V3::new(0.5, 0.5, 0.0)));
        m.verts[side].y = 0.7;
        m.verts[inner].z = 1.0;
        let before = m.verts[side];
        let all: Vec<usize> = (0..m.verts.len()).collect();
        smooth_verts(&mut m, &all, 0.5, 3).unwrap();
        assert_eq!(m.verts[side], before); // Blender pulls boundaries inwards; here they keep their shape
        assert!(m.verts[inner].z < 0.5);
        assert!(smooth_verts(&mut m, &all, f64::INFINITY, 1).is_err());
        assert!(smooth_verts(&mut m, &all, 0.5, 20_000).is_err());
    }
}

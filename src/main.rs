//! File-only Nightreign harness for the unmodified MIT-licensed ERCS v2.55.1 solver.
//! Matches actual FLVER bind bones against the original c0000 HKX skeleton.
#![allow(dead_code)]
mod cloth_render_scale { pub const MAX_TRANSFORMS: usize = 16_384; }
mod equipment_retarget;
use equipment_retarget::{Bone, LocalPose, Plan, equipment_mesh_reference};
use glam::{DMat4, DQuat, DVec3};
use serde_json::{Value, json};
use std::{collections::HashMap, env, fs};
mod clips;

fn bones(file: &str) -> Vec<Bone> {
    let data: Value = serde_json::from_str(&fs::read_to_string(file).expect("read skeleton")).unwrap();
    data.as_array().unwrap().iter().map(|r| {
        let parent = r["parent"].as_i64().unwrap();
        let values: [f64; 16] = r["matrix"].as_array().unwrap().iter()
            .map(|v| v.as_f64().unwrap()).collect::<Vec<_>>().try_into().unwrap();
        let m = DMat4::from_cols_array(&values);
        let (scale, rotation, translation) = m.to_scale_rotation_translation();
        assert!((DMat4::from_scale_rotation_translation(scale, rotation, translation) - m).to_cols_array()
            .iter().all(|x| x.abs() < 1e-5), "unsupported bind matrix {}", r["name"]);
        Bone { name: r["name"].as_str().unwrap().to_owned(), parent: (parent>=0).then_some(parent as usize),
            reference: LocalPose { translation, rotation, scale } }
    }).collect()
}
fn index(b: &[Bone]) -> HashMap<&str, usize> {
    b.iter().enumerate().map(|(i,b)| (b.name.as_str(), i)).collect()
}
fn pos(m: DMat4) -> DVec3 { m.w_axis.truncate() }
fn point(v: DVec3) -> [f64;3] { v.to_array() }
fn native_grip(plan: &Plan, hand: usize, weapon: usize, f: &equipment_retarget::Frame) -> DMat4 {
    let src = f.source_model().unwrap();
    plan.bone_attachment_pose(hand, f).unwrap() * src[hand].inverse() * src[weapon]
}
fn main() {
    let args: Vec<_> = env::args().collect();
    if args.get(1).map(String::as_str) == Some("clips") {
        clips::run(&args[2..]);
        return;
    }
    assert_eq!(args.len(),4,"ercs-nightreign-fit HKX.json FLVER.json report.json");
    let src = bones(&args[1]); let from = index(&src);
    let flv = equipment_mesh_reference(&src, &bones(&args[2])).expect("import FLVER bind skeleton");
    let to = index(&flv);
    let scale_trial = |which: &str| -> f64 {
        if which.ends_with("_Clavicle") { 1.14 }
        else if which.ends_with("_Hand") { 1.15 }
        else if ["_Finger11","_Finger12","_Finger21","_Finger22","_Finger31","_Finger32","_Finger41","_Finger42"].iter().any(|j| which.ends_with(j)) { 1.20 }
        else { 1.0 }
    };
    let mut target = flv.clone();
    for b in &mut target { b.reference.translation *= scale_trial(&b.name); }
    let mut plan = Plan::new(src.clone(), target, &[]).expect("build retarget plan");
    plan.calibrate_limb_directions();
    let mut frame = plan.new_frame();
    let mut summary = vec![];
    let rest = src.iter().map(|b| b.reference).collect::<Vec<_>>();
    for (generation, factor) in [(1,0.),(2,0.42),(3,1.),(4,0.)] {
        let mut pose=rest.clone();
        let mut refs=plan.new_frame();
        plan.prepare(&rest, 0, &mut refs).unwrap();
        let source_model = refs.source_model().unwrap();
        for side in ["L","R"] {
            let get=|stem: &str| from[format!("{side}_{stem}").as_str()];
            let hand=get("Hand"); let center=pos(source_model[hand]);
            let along=(pos(source_model[get("Finger2")])-center).normalize();
            let across=(pos(source_model[get("Finger4")])-pos(source_model[get("Finger1")])).normalize();
            let inward=(pos(source_model[get("Weapon")])-center).dot(along.cross(across)).signum()*along.cross(across).normalize();
            for digit in 1..=4 {
                let base=format!("Finger{digit}");
                let joints=[get(&base),get(&format!("{base}1")),get(&format!("{base}2"))];
                for (n,&i) in joints.iter().enumerate() {
                    let direction=(pos(source_model[joints[if n==0 {1} else {2}]])-pos(source_model[joints[if n==0 {0} else {1}]])).normalize();
                    let axis=direction.cross(inward).normalize();
                    let parent=src[i].parent.unwrap();
                    let (_, orient, _)=source_model[parent].to_scale_rotation_translation();
                    pose[i].rotation=(DQuat::from_axis_angle(orient.inverse()*axis,[0.78,0.85,0.56][n]*factor)*pose[i].rotation).normalize();
                }
            }
        }
        plan.prepare(&pose,generation,&mut frame).expect("retarget pose");
        let ret=frame.outputs().unwrap();
        assert_eq!(ret.generation,generation);
        if factor==0.0 {
            let bind_error=ret.skinning.iter().flat_map(|m| (*m-DMat4::IDENTITY).to_cols_array()).map(f64::abs).fold(0.0,f64::max);
            assert!(bind_error < 1e-5,"bind frame drifts: {bind_error}");
        }
        let mut hands=Vec::<Value>::new();
        for side in ["L","R"] {
            let src_idx=|stem: &str| from[format!("{side}_{stem}").as_str()];
            let dst_idx=|stem: &str| to[format!("{side}_{stem}").as_str()];
            let hand=dst_idx("Hand"); let elbow=dst_idx("Forearm");
            let wrist=pos(ret.model[hand]);
            let weapon=src_idx("Weapon"); let src_hand=src_idx("Hand");
            let native=source_model[weapon];
            let uncompensated=plan.bone_attachment_pose(hand,&frame).unwrap() * source_model[src_hand].inverse() * native;
            let corrected=plan.attachment_pose(hand,&frame).unwrap() * source_model[src_hand].inverse() * native;
            let delta=pos(corrected)-pos(uncompensated);
            assert!((0.005..0.10).contains(&delta.length()),"unexpected or absent grip shift: {delta:?}");
            assert!((corrected.x_axis-uncompensated.x_axis).length()<1e-9,"weapon rotation changed");
            let measured=(wrist-pos(ret.model[elbow])).length();
            let original=flv[hand].reference.translation.length();
            assert!((measured/original-1.15).abs()<1e-5);
            for d in 1..=4 {
                let base=format!("Finger{d}");
                let a=dst_idx(&base); let b=dst_idx(&format!("{base}1")); let c=dst_idx(&format!("{base}2"));
                for (x,y) in [(a,b),(b,c)] {
                    let actual=(pos(ret.model[y])-pos(ret.model[x])).length();
                    assert!((actual/flv[y].reference.translation.length()-1.2).abs()<1e-5);
                }
            }
            hands.push(json!({"side":side,"forearm_actual":measured,"forearm_original":original,
                "grip_without_calibration":point(pos(uncompensated)),"grip_with_calibration":point(pos(corrected)),
                "grip_shift_mm":delta.length()*1000.,"grip_shift_xyz_mm":point(delta*1000.)}));
        }
        summary.push(json!({"pose":factor,"hands":hands}));
    }
    fs::write(&args[3],serde_json::to_string_pretty(&json!({"runtime":false,"source_bones":src.len(),"target_bones":flv.len(),"forearm_factor":1.15,"finger_segment_factor":1.20,"comparisons":summary})).unwrap()).unwrap();
    println!("Nightreign bind + two synthetic grips + return-to-bind passed; report: {}",args[3]);
}

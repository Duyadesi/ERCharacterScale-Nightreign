use super::{bones, index, pos, DMat4, DQuat, DVec3, LocalPose, Plan, Value, equipment_mesh_reference, fs, json};

fn matrices(xs: &[DMat4]) -> Vec<[f64; 16]> {
    xs.iter().map(DMat4::to_cols_array).collect()
}

fn input(path: &str) -> Value {
    serde_json::from_str(&fs::read_to_string(path).unwrap()).unwrap()
}

pub(super) fn run(args: &[String]) {
    assert_eq!(args.len(), 5, "clips HKX.json FLVER.json clips.json proportions.json poses.json");
    let source = bones(&args[0]);
    let target = equipment_mesh_reference(&source, &bones(&args[1])).expect("import FLVER bind skeleton");
    let proportions = input(&args[3]);
    let mut modified = target.clone();
    let by_name = index(&target);
    for (name, scale) in proportions.as_object().expect("bone factor object") {
        let factor = scale.as_f64().expect("numeric factor");
        assert!((0.5..=1.5).contains(&factor), "unsafe preview factor for {name}");
        assert!(name.starts_with("L_") || name.starts_with("R_"), "only bilateral arm and finger edits are supported");
        let (_, stem) = name.split_once('_').unwrap();
        assert!(matches!(stem, "Clavicle" | "UpperArm" | "Forearm" | "Hand") ||
            matches!(stem.as_bytes(), [b'F', b'i', b'n', b'g', b'e', b'r', b'0'..=b'4', b'1' | b'2']),
            "unsupported proportion bone {name}");
        let opposite = format!("{}_{}", if name.starts_with('L') { "R" } else { "L" }, stem);
        assert_eq!(proportions[&opposite].as_f64(), Some(factor), "sides must use the same recipe");
        modified[by_name[name.as_str()]].reference.translation *= factor;
    }
    let mut baseline = Plan::new(source.clone(), target.clone(), &[]).expect("original proportions");
    baseline.calibrate_limb_directions();
    let mut candidate = Plan::new(source.clone(), modified.clone(), &[]).expect("candidate proportions");
    candidate.calibrate_limb_directions();
    let mut base_frame = baseline.new_frame();
    let mut test_frame = candidate.new_frame();
    let rest = source.iter().map(|b| b.reference).collect::<Vec<_>>();
    baseline.prepare(&rest, 0, &mut base_frame).unwrap();
    candidate.prepare(&rest, 0, &mut test_frame).unwrap();
    let bind_base = base_frame.outputs().unwrap().model.to_vec();
    let bind_candidate = test_frame.outputs().unwrap().model.to_vec();
    let src_names = index(&source);
    let pose_input = input(&args[2]);
    let mut results = Vec::new();
    let mut generation = 0;
    for clip in pose_input.as_array().unwrap() {
        let tracks = clip["tracks"].as_array().unwrap();
        let mut results_in_clip = Vec::new();
        for frame in clip["frames"].as_array().unwrap() {
            let mut pose = rest.clone();
            let trs = frame["trs"].as_array().unwrap();
            assert_eq!(tracks.len(), trs.len());
            for (track, trs) in tracks.iter().zip(trs) {
                let trs: Vec<_> = trs.as_array().unwrap().iter().map(|x| x.as_f64().unwrap()).collect();
                assert_eq!(trs.len(), 10);
                pose[track.as_u64().unwrap() as usize] = LocalPose {
                    translation: DVec3::from_slice(&trs[0..3]),
                    rotation: DQuat::from_slice(&trs[3..7]).normalize(),
                    scale: DVec3::from_slice(&trs[7..10]),
                };
            }
            generation += 1;
            baseline.prepare(&pose, generation, &mut base_frame).expect("original clip pose");
            candidate.prepare(&pose, generation, &mut test_frame).expect("retargeted clip pose");
            let original_model = base_frame.source_model().unwrap();
            let base = base_frame.outputs().unwrap();
            let test = test_frame.outputs().unwrap();
            let mut offsets = serde_json::Map::new();
            for name in proportions.as_object().unwrap().keys() {
                let j = by_name[name.as_str()];
                let i = src_names[name.as_str()];
                let parent = source[i].parent.unwrap();
                let target_parent = by_name[source[parent].name.as_str()];
                let offset = (pos(test.model[j]) - pos(base.model[j]))
                    - (pos(test.model[target_parent]) - pos(base.model[target_parent]));
                offsets.insert(name.clone(), json!(original_model[parent].inverse().transform_vector3(offset).to_array()));
            }
            let mut anchors = Vec::new();
            for side in ["L", "R"] {
                let wrist = format!("{side}_Hand");
                let elbow = format!("{side}_Forearm");
                let weapon = format!("{side}_Weapon");
                let i = by_name[wrist.as_str()];
                let hand_local = original_model[src_names[wrist.as_str()]].inverse() * original_model[src_names[weapon.as_str()]];
                let no_correction = candidate.bone_attachment_pose(i, &test_frame).unwrap() * hand_local;
                let corrected = candidate.attachment_pose(i, &test_frame).unwrap() * hand_local;
                let base_weapon = baseline.bone_attachment_pose(i, &base_frame).unwrap() * hand_local;
                assert!((corrected.x_axis - no_correction.x_axis).abs().max_element() < 1e-10);
                let native_hand = candidate.bone_attachment_pose(i, &test_frame).unwrap();
                let weapon_offset = native_hand.inverse().transform_vector3(pos(corrected) - pos(no_correction));
                offsets.insert(weapon, json!(weapon_offset.to_array()));
                let j = by_name[elbow.as_str()];
                anchors.push(json!({
                    "side": side,
                    "original": base_weapon.to_cols_array(),
                    "retargeted": corrected.to_cols_array(),
                    "retargeted_no_grip_correction": no_correction.to_cols_array(),
                    "wrist_shift_mm": (pos(test.model[i])-pos(base.model[i])).length()*1000.0,
                    "forearm_original_m": (pos(base.model[i])-pos(base.model[j])).length(),
                    "forearm_retargeted_m": (pos(test.model[i])-pos(test.model[j])).length(),
                    "grip_correction_mm": (pos(corrected)-pos(no_correction)).length()*1000.0,
                }));
            }
            results_in_clip.push(json!({
                "frame": frame["frame"],
                "original_skin": matrices(base.skinning),
                "retargeted_skin": matrices(test.skinning),
                "hkx_translation_offsets": offsets,
                "anchors": anchors,
            }));
        }
        results.push(json!({"clip": clip["clip"], "duration": clip["duration"], "frames": results_in_clip}));
    }
    assert!(generation > 0);
    let output = json!({
        "runtime": false, "frames_evaluated": generation,
        "bone_names": target.iter().map(|b| &b.name).collect::<Vec<_>>(),
        "original_bind": matrices(&bind_base), "retargeted_bind": matrices(&bind_candidate),
        "proportions": proportions, "clips": results
    });
    let path = &args[4];
    fs::write(path, serde_json::to_vec(&output).unwrap()).unwrap();
    println!("Validated {generation} real animation frames; {path}");
}

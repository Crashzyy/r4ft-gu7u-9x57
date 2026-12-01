use std::fs;
use std::path::{Component, Path, PathBuf};

use sim_core::{CamProfileEntry, EngineConfig, HeadFlowCurve};

const MAX_CONFIG_FILE_BYTES: u64 = 4 * 1024 * 1024;
const MAX_PART_LIST_FILE_BYTES: u64 = 4 * 1024 * 1024;

/// Metadata entry for an engine configuration preset (`.json` or modular bundle directory)
/// discovered under `assets/engines/`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PresetEntry {
    pub file_name: String,
    pub display_name: String,
    pub path: PathBuf,
    pub is_bundle: bool,
}

#[inline]
fn is_valid_assets_dir(dir: &Path) -> bool {
    dir.join("engines").is_dir() && dir.join("audio").is_dir()
}

/// Resolves the project `assets/` root directory across local workspace, executable-relative
/// distributions, and compile-time Cargo manifest fallback.
pub fn resolve_assets_dir() -> PathBuf {
    let mut candidates = Vec::with_capacity(5);
    candidates.push(PathBuf::from("./assets"));

    if let Ok(exe_path) = std::env::current_exe()
        && let Some(exe_dir) = exe_path.parent()
    {
        candidates.push(exe_dir.join("assets"));
        candidates.push(exe_dir.join("../assets"));
        candidates.push(exe_dir.join("../../assets"));
    }

    let manifest_fallback = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../assets");
    candidates.push(manifest_fallback.clone());

    for candidate in candidates {
        if is_valid_assets_dir(&candidate) {
            return fs::canonicalize(&candidate).unwrap_or(candidate);
        }
    }

    manifest_fallback
}

/// Lists and cleanly sorts all valid `.json` presets and modular bundle directories
/// from `assets_dir/engines/`.
pub fn list_engine_presets(assets_dir: &Path) -> Vec<PresetEntry> {
    let engines_dir = assets_dir.join("engines");
    let Ok(entries) = fs::read_dir(&engines_dir) else {
        return Vec::new();
    };

    let mut presets = Vec::new();
    for entry in entries.flatten() {
        let path = entry.path();
        let Ok(meta) = fs::symlink_metadata(&path) else {
            continue;
        };
        if meta.file_type().is_symlink() {
            continue;
        }
        let Some(file_name) = path
            .file_name()
            .and_then(|name| name.to_str())
            .map(ToOwned::to_owned)
        else {
            continue;
        };
        if file_name.starts_with('.') {
            continue;
        }

        if meta.file_type().is_file() {
            let is_json = path
                .extension()
                .and_then(|ext| ext.to_str())
                .is_some_and(|ext| ext.eq_ignore_ascii_case("json"));
            if !is_json {
                continue;
            }
            if let Ok(cfg) = load_engine_config(&path) {
                let trimmed = cfg.name.trim();
                let display_name = if trimmed.is_empty() {
                    file_name.clone()
                } else {
                    trimmed.to_owned()
                };
                presets.push(PresetEntry {
                    file_name,
                    display_name,
                    path,
                    is_bundle: false,
                });
            }
        } else if meta.file_type().is_dir() {
            let engine_json = path.join("engine.json");
            let has_regular_engine_json = fs::symlink_metadata(&engine_json)
                .is_ok_and(|m| !m.file_type().is_symlink() && m.file_type().is_file());
            if !has_regular_engine_json {
                continue;
            }
            if let Ok(cfg) = load_engine_config(&path) {
                let trimmed = cfg.name.trim();
                let base = if trimmed.is_empty() {
                    file_name.as_str()
                } else {
                    trimmed
                };
                let display_name = format!("{base} [Bundle]");
                presets.push(PresetEntry {
                    file_name,
                    display_name,
                    path,
                    is_bundle: true,
                });
            }
        }
    }

    presets.sort_by_key(preset_sort_key);
    presets
}

fn preset_sort_key(entry: &PresetEntry) -> (u8, String, String, bool) {
    let lower_file = entry.file_name.to_ascii_lowercase();
    let rank = match lower_file.as_str() {
        "car_v8_xpipe.json" => 0,
        "car_v8_twinturbo_dct.json" => 1,
        "car_boxer_ej25_turbo.json" => 2,
        "car_rotary_2rotor.json" => 3,
        "moto_155_sohc_vva.json" => 4,
        "moto_250_single_dohc.json" => 5,
        "moto_1000_i4_superbike.json" => 6,
        _ if lower_file.contains("stress") || lower_file.contains("60cyl") => 200,
        _ => 100,
    };
    (
        rank,
        entry.display_name.to_ascii_lowercase(),
        lower_file,
        entry.is_bundle,
    )
}

fn has_null_or_control_in_os_str(path: &Path) -> bool {
    path.as_os_str().as_encoded_bytes().contains(&0)
}

fn validate_safe_save_path(path: &Path) -> Result<(), String> {
    if path.as_os_str().is_empty() {
        return Err("Preset path cannot be empty".into());
    }
    if has_null_or_control_in_os_str(path) {
        return Err("Preset path cannot contain NUL bytes".into());
    }

    for comp in path.components() {
        match comp {
            Component::ParentDir => {
                return Err(format!(
                    "Preset path '{}' cannot contain '..' traversal components",
                    path.display()
                ));
            }
            Component::Normal(seg) if seg.as_encoded_bytes().contains(&b'\\') => {
                return Err(format!(
                    "Preset path '{}' cannot contain backslash characters",
                    path.display()
                ));
            }
            _ => {}
        }
    }

    let Some(file_name) = path.file_name().and_then(|n| n.to_str()) else {
        return Err(format!(
            "Preset path '{}' must have a valid UTF-8 filename",
            path.display()
        ));
    };
    if file_name.is_empty() || file_name.starts_with('.') {
        return Err(format!(
            "Preset filename '{file_name}' cannot be empty or hidden dotfile"
        ));
    }
    if file_name.chars().any(|c| c.is_control() || c == '/' || c == '\\') {
        return Err(format!(
            "Preset filename '{file_name}' contains forbidden characters"
        ));
    }
    let has_json_ext = file_name.len() > 5
        && file_name.as_bytes()[file_name.len() - 5..].eq_ignore_ascii_case(b".json");
    if !has_json_ext {
        return Err(format!(
            "Preset filename '{file_name}' must have a non-empty stem and .json extension"
        ));
    }

    if let Ok(meta) = fs::symlink_metadata(path)
        && (meta.file_type().is_symlink() || !meta.file_type().is_file())
    {
        return Err(format!(
            "Refusing to overwrite symlink or non-file preset target '{}'",
            path.display()
        ));
    }

    // Check deepest existing ancestor directory is neither a symlink nor a non-directory.
    ensure_ancestor_dir_safe(path)?;

    Ok(())
}

fn ensure_ancestor_dir_safe(path: &Path) -> Result<(), String> {
    let mut anc = path.parent();
    while let Some(dir) = anc {
        if dir.as_os_str().is_empty() {
            break;
        }
        match fs::symlink_metadata(dir) {
            Ok(meta) => {
                if meta.file_type().is_symlink() || !meta.file_type().is_dir() {
                    return Err(format!(
                        "Refusing symlink or non-directory ancestor '{}'",
                        dir.display()
                    ));
                }
                break;
            }
            Err(_) => {
                anc = dir.parent();
            }
        }
    }
    Ok(())
}

fn ensure_existing_dir_not_symlink(dir: &Path, label: &str) -> Result<(), String> {
    if let Ok(meta) = fs::symlink_metadata(dir)
        && (meta.file_type().is_symlink() || !meta.file_type().is_dir())
    {
        return Err(format!(
            "{label} '{}' is a symlink or not a directory",
            dir.display()
        ));
    }
    Ok(())
}

fn validate_single_leaf_name(raw: &str, label: &str) -> Result<(), String> {
    if raw.is_empty() {
        return Err(format!("{label} cannot be empty"));
    }
    if raw.contains('\0') || raw.chars().any(|c| c.is_control()) {
        return Err(format!("{label} contains forbidden control or NUL characters"));
    }
    if raw.contains('/') || raw.contains('\\') || raw.contains(':') {
        return Err(format!("{label} '{raw}' cannot contain path separators"));
    }
    if raw == "." || raw == ".." || raw.starts_with('.') || raw.contains("..") {
        return Err(format!(
            "{label} '{raw}' cannot be '.'/'..', contain '..', or be hidden"
        ));
    }
    let mut comps = Path::new(raw).components();
    if !matches!((comps.next(), comps.next()), (Some(Component::Normal(_)), None)) {
        return Err(format!(
            "{label} '{raw}' must be a single normal path component"
        ));
    }
    Ok(())
}

/// Converts a user-supplied engine or bundle name into a safe lowercase kebab-case folder slug.
pub fn slugify_bundle_name(raw: &str) -> String {
    const MAX_SLUG_LEN: usize = 120;
    let stripped_ctrl: String = raw.trim().chars().filter(|c| !c.is_control()).collect();
    let normalized_slashes = stripped_ctrl.replace('\\', "/");
    let leaf = normalized_slashes
        .rsplit('/')
        .find(|seg| !seg.is_empty() && *seg != "." && *seg != "..")
        .unwrap_or("");
    let stem = if leaf.len() >= 5 && leaf.as_bytes()[leaf.len() - 5..].eq_ignore_ascii_case(b".json") {
        &leaf[..leaf.len() - 5]
    } else {
        leaf
    };
    let mut slug = String::with_capacity(stem.len().min(MAX_SLUG_LEN));
    let mut prev_dash = false;
    for ch in stem.chars() {
        if slug.len() >= MAX_SLUG_LEN {
            break;
        }
        if ch.is_ascii_alphanumeric() {
            slug.push(ch.to_ascii_lowercase());
            prev_dash = false;
        } else if !slug.is_empty() && !prev_dash {
            slug.push('-');
            prev_dash = true;
        }
    }
    let trimmed = slug.trim_matches('-');
    if trimmed.is_empty() {
        "custom-engine".to_owned()
    } else {
        trimmed.to_owned()
    }
}

/// Strictly validates a leaf preset filename inside `assets_dir/engines/`, rejecting any
/// path separators, `..`, NUL bytes, hidden dotfiles, non-`.json` names, or symlink escapes.
pub fn resolve_safe_preset_path(assets_dir: &Path, raw_filename: &str) -> Result<PathBuf, String> {
    validate_single_leaf_name(raw_filename, "Preset filename")?;
    let has_json_ext = raw_filename.len() > 5
        && raw_filename.as_bytes()[raw_filename.len() - 5..].eq_ignore_ascii_case(b".json");
    if !has_json_ext {
        return Err(format!(
            "Preset filename '{raw_filename}' must end with .json"
        ));
    }

    ensure_existing_dir_not_symlink(assets_dir, "Assets directory")?;
    let engines_dir = assets_dir.join("engines");
    ensure_existing_dir_not_symlink(&engines_dir, "Engines directory")?;

    let target = engines_dir.join(raw_filename);
    if let Ok(meta) = fs::symlink_metadata(&target)
        && (meta.file_type().is_symlink() || !meta.file_type().is_file())
    {
        return Err(format!(
            "Refusing symlink or non-file preset target '{}'",
            target.display()
        ));
    }

    if engines_dir.exists() {
        let canon_engines = fs::canonicalize(&engines_dir).map_err(|e| {
            format!(
                "Failed to canonicalize engines dir '{}': {e}",
                engines_dir.display()
            )
        })?;
        if target.exists() {
            let canon_target = fs::canonicalize(&target).map_err(|e| {
                format!(
                    "Failed to canonicalize preset target '{}': {e}",
                    target.display()
                )
            })?;
            if canon_target.parent() != Some(canon_engines.as_path()) {
                return Err(format!(
                    "Preset target '{}' escapes '{}'",
                    canon_target.display(),
                    canon_engines.display()
                ));
            }
        }
    }

    validate_safe_save_path(&target)?;
    Ok(target)
}

/// Strictly validates a modular bundle directory name inside `assets_dir/engines/`, rejecting
/// path traversal, separators, NUL bytes, hidden dotdirs, or symlinked targets/ancestors.
pub fn resolve_safe_bundle_dir(
    assets_dir: &Path,
    dir_name_or_slug: &str,
) -> Result<PathBuf, String> {
    const BUNDLE_FILES: [&str; 8] = [
        "engine.json",
        "ignition.json",
        "vehicle.json",
        "parts/head.json",
        "parts/camshaft.json",
        "parts/intake.json",
        "parts/exhaust.json",
        "parts/fuel.json",
    ];

    validate_single_leaf_name(dir_name_or_slug, "Bundle directory")?;
    if assets_dir.as_os_str().is_empty() || has_null_or_control_in_os_str(assets_dir) {
        return Err("Assets directory path cannot be empty or contain NUL bytes".into());
    }

    ensure_existing_dir_not_symlink(assets_dir, "Assets directory")?;
    let engines_dir = assets_dir.join("engines");
    ensure_ancestor_dir_safe(&engines_dir)?;
    ensure_existing_dir_not_symlink(&engines_dir, "Engines directory")?;

    let bundle_dir = engines_dir.join(dir_name_or_slug);
    ensure_existing_dir_not_symlink(&bundle_dir, "Bundle target")?;
    ensure_existing_dir_not_symlink(&bundle_dir.join("parts"), "Bundle parts directory")?;

    for rel in BUNDLE_FILES {
        let target_file = bundle_dir.join(rel);
        if let Ok(meta) = fs::symlink_metadata(&target_file)
            && (meta.file_type().is_symlink() || !meta.file_type().is_file())
        {
            return Err(format!(
                "Refusing symlink or non-file bundle target '{}'",
                target_file.display()
            ));
        }
    }

    if engines_dir.exists() {
        let canon_engines = fs::canonicalize(&engines_dir).map_err(|e| {
            format!(
                "Failed to canonicalize engines dir '{}': {e}",
                engines_dir.display()
            )
        })?;
        if bundle_dir.exists() {
            let canon_bundle = fs::canonicalize(&bundle_dir).map_err(|e| {
                format!(
                    "Failed to canonicalize bundle dir '{}': {e}",
                    bundle_dir.display()
                )
            })?;
            if canon_bundle.parent() != Some(canon_engines.as_path()) {
                return Err(format!(
                    "Bundle directory '{}' escapes '{}'",
                    canon_bundle.display(),
                    canon_engines.display()
                ));
            }
        }
    }

    Ok(bundle_dir)
}

/// Resolves and writes a preset JSON strictly inside `assets_dir/engines/` with symlink & traversal checks.
pub fn save_preset_in_engines_dir(
    assets_dir: &Path,
    raw_filename: &str,
    cfg: &EngineConfig,
) -> Result<PathBuf, String> {
    let target = resolve_safe_preset_path(assets_dir, raw_filename)?;
    save_engine_config(&target, cfg)?;
    Ok(target)
}

/// Validates `cfg` and writes an 8-file modular bundle strictly inside `assets_dir/engines/<slug>/`.
pub fn save_bundle_in_engines_dir(
    assets_dir: &Path,
    dir_name_or_slug: &str,
    cfg: &EngineConfig,
) -> Result<PathBuf, String> {
    cfg.validate()?;
    let bundle_dir = resolve_safe_bundle_dir(assets_dir, dir_name_or_slug)?;
    cfg.to_modular_bundle().save_to_dir(&bundle_dir)?;
    Ok(bundle_dir)
}

/// Reads and validates an `EngineConfig` from either a single `.json` file or a modular bundle directory.
pub fn load_engine_config(path: &Path) -> Result<EngineConfig, String> {
    if path.as_os_str().is_empty() || has_null_or_control_in_os_str(path) {
        return Err("Invalid empty or NUL preset path".into());
    }
    let meta = fs::symlink_metadata(path)
        .map_err(|e| format!("Failed to read engine preset '{}': {e}", path.display()))?;
    if meta.file_type().is_symlink() {
        return Err(format!(
            "Refusing to read symlink engine preset '{}'",
            path.display()
        ));
    }
    if meta.file_type().is_dir() {
        ensure_existing_dir_not_symlink(&path.join("parts"), "Bundle parts directory")?;
        return EngineConfig::load_from_bundle_dir(path);
    }
    if !meta.file_type().is_file() {
        return Err(format!(
            "Refusing to read non-file engine preset '{}'",
            path.display()
        ));
    }
    if meta.len() > MAX_CONFIG_FILE_BYTES {
        return Err(format!(
            "Engine preset '{}' exceeds maximum size ({} bytes)",
            path.display(),
            MAX_CONFIG_FILE_BYTES
        ));
    }
    let raw = fs::read_to_string(path)
        .map_err(|e| format!("Failed to read engine preset '{}': {e}", path.display()))?;
    EngineConfig::from_json_str(&raw)
        .map_err(|e| format!("Invalid engine preset '{}': {e}", path.display()))
}

/// Validates and pretty-writes an `EngineConfig` JSON file to disk.
pub fn save_engine_config(path: &Path, cfg: &EngineConfig) -> Result<(), String> {
    validate_safe_save_path(path)?;
    cfg.validate()?;
    let mut json = cfg.to_json_pretty()?;
    json.push('\n');

    if let Some(parent) = path.parent().filter(|p| !p.as_os_str().is_empty()) {
        fs::create_dir_all(parent).map_err(|e| {
            format!(
                "Failed to create preset directory '{}': {e}",
                parent.display()
            )
        })?;
    }

    // Re-check right before write in case a symlink was swapped in.
    if let Ok(meta) = fs::symlink_metadata(path)
        && (meta.file_type().is_symlink() || !meta.file_type().is_file())
    {
        return Err(format!(
            "Refusing to write to symlink or non-file '{}'",
            path.display()
        ));
    }

    fs::write(path, json)
        .map_err(|e| format!("Failed to write engine preset '{}': {e}", path.display()))
}

/// Loads `assets/branding/icon.png` into an `egui::IconData` RGBA payload.
pub fn load_app_icon(assets_dir: &Path) -> Option<egui::IconData> {
    let primary = assets_dir.join("branding").join("icon.png");
    let icon_path = if primary.is_file() {
        primary
    } else {
        let fallback = assets_dir.join("icon.png");
        if fallback.is_file() {
            fallback
        } else {
            return None;
        }
    };

    let bytes = fs::read(&icon_path).ok()?;
    let dyn_img = image::load_from_memory(&bytes).ok()?;
    let rgba = dyn_img.to_rgba8();
    let (width, height) = rgba.dimensions();
    if width == 0 || height == 0 {
        return None;
    }

    Some(egui::IconData {
        rgba: rgba.into_raw(),
        width,
        height,
    })
}

/// Loads preset camshaft profiles from `assets/parts/cam_profiles.json`.
pub fn load_cam_profiles(assets_dir: &Path) -> Vec<CamProfileEntry> {
    load_json_part_list(&assets_dir.join("parts").join("cam_profiles.json"))
}

/// Loads cylinder head CFM flow curves from `assets/parts/head_flow_tables.json`.
pub fn load_head_flow_tables(assets_dir: &Path) -> Vec<HeadFlowCurve> {
    load_json_part_list(&assets_dir.join("parts").join("head_flow_tables.json"))
}

fn load_json_part_list<T: serde::de::DeserializeOwned>(path: &Path) -> Vec<T> {
    let Ok(meta) = fs::symlink_metadata(path) else {
        return Vec::new();
    };
    if meta.file_type().is_symlink()
        || !meta.file_type().is_file()
        || meta.len() > MAX_PART_LIST_FILE_BYTES
    {
        return Vec::new();
    }
    let Ok(raw) = fs::read_to_string(path) else {
        return Vec::new();
    };
    serde_json::from_str::<Vec<T>>(&raw).unwrap_or_default()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{SystemTime, UNIX_EPOCH};

    #[test]
    fn resolves_repo_assets_and_lists_all_presets_cleanly() {
        let assets_dir = resolve_assets_dir();
        assert!(assets_dir.join("engines").is_dir());
        assert!(assets_dir.join("audio").is_dir());

        let presets = list_engine_presets(&assets_dir);
        assert!(presets.len() >= 8);
        assert_eq!(presets[0].file_name, "car_v8_xpipe.json");
        assert!(
            presets
                .iter()
                .any(|p| p.file_name == "moto_155_sohc_vva.json")
        );
        assert!(
            presets
                .iter()
                .any(|p| p.is_bundle && p.file_name == "honda-k20a-type-r")
        );
        assert!(
            presets
                .iter()
                .any(|p| p.is_bundle && p.file_name == "pro-mod-v8-nitro-600")
        );
        assert_eq!(
            presets.last().map(|p| p.file_name.as_str()),
            Some("car_60cyl_stress.json")
        );
    }

    #[test]
    fn loads_icon_and_parts_libraries() {
        let assets_dir = resolve_assets_dir();

        let icon = load_app_icon(&assets_dir).expect("branding/icon.png should load");
        assert!(icon.width > 0 && icon.height > 0);
        assert_eq!(icon.rgba.len(), (icon.width * icon.height * 4) as usize);

        let cams = load_cam_profiles(&assets_dir);
        assert!(!cams.is_empty());

        let heads = load_head_flow_tables(&assets_dir);
        assert!(!heads.is_empty());
    }

    #[test]
    fn roundtrips_engine_config_save_and_load() {
        let assets_dir = resolve_assets_dir();
        let src_path = assets_dir.join("engines").join("moto_155_sohc_vva.json");
        let cfg = load_engine_config(&src_path).expect("valid preset");

        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0);
        let temp_dir = std::env::temp_dir().join(format!("engine_sim_assets_test_{nanos}"));
        let dest = temp_dir.join("nested").join("custom_preset.json");

        save_engine_config(&dest, &cfg).expect("save succeeds");
        let reloaded = load_engine_config(&dest).expect("reload succeeds");
        assert_eq!(reloaded.name, cfg.name);
        assert_eq!(reloaded.stroke_mm, cfg.stroke_mm);

        let _ = fs::remove_dir_all(&temp_dir);
    }

    #[test]
    fn missing_directories_fail_gracefully() {
        let missing = Path::new("/nonexistent/engine_sim_assets_dir");
        assert!(list_engine_presets(missing).is_empty());
        assert!(load_app_icon(missing).is_none());
        assert!(load_cam_profiles(missing).is_empty());
        assert!(load_head_flow_tables(missing).is_empty());
        assert!(load_engine_config(&missing.join("nope.json")).is_err());
    }

    #[test]
    fn saves_lists_and_reloads_modular_bundle_alongside_json_presets() {
        let repo_assets = resolve_assets_dir();
        let cfg = load_engine_config(&repo_assets.join("engines").join("car_v8_xpipe.json"))
            .expect("valid v8 preset");

        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0);
        let temp_root = std::env::temp_dir().join(format!(
            "engine_sim_bundle_assets_{}_{nanos}",
            std::process::id()
        ));
        let assets_dir = temp_root.join("assets");
        fs::create_dir_all(assets_dir.join("engines")).expect("create engines dir");

        save_preset_in_engines_dir(&assets_dir, "single_v8.json", &cfg).expect("save single json");
        let slug = slugify_bundle_name("My Custom V8 Bundle!");
        assert_eq!(slug, "my-custom-v8-bundle");
        let bundle_dir = save_bundle_in_engines_dir(&assets_dir, &slug, &cfg)
            .expect("save modular bundle");

        for rel in [
            "engine.json",
            "ignition.json",
            "vehicle.json",
            "parts/head.json",
            "parts/camshaft.json",
            "parts/intake.json",
            "parts/exhaust.json",
            "parts/fuel.json",
        ] {
            assert!(bundle_dir.join(rel).is_file(), "missing bundle file {rel}");
        }

        let listed = list_engine_presets(&assets_dir);
        assert_eq!(listed.len(), 2);
        let json_entry = listed
            .iter()
            .find(|p| !p.is_bundle)
            .expect("single json preset listed");
        assert_eq!(json_entry.file_name, "single_v8.json");
        assert!(!json_entry.display_name.contains("[Bundle]"));

        let bundle_entry = listed
            .iter()
            .find(|p| p.is_bundle)
            .expect("modular bundle preset listed");
        assert_eq!(bundle_entry.file_name, "my-custom-v8-bundle");
        assert_eq!(bundle_entry.path, bundle_dir);
        assert!(bundle_entry.display_name.ends_with("[Bundle]"));

        let reloaded = load_engine_config(&bundle_dir).expect("reload bundle via load_engine_config");
        assert_eq!(reloaded.name, cfg.name);
        assert_eq!(reloaded.layout, cfg.layout);
        assert_eq!(reloaded.total_cylinders(), cfg.total_cylinders());
        assert!((reloaded.stroke_mm - cfg.stroke_mm).abs() < 1e-9);
        assert!((reloaded.redline_rpm - cfg.redline_rpm).abs() < 1e-9);
        assert_eq!(reloaded.exhaust_topology, cfg.exhaust_topology);
        assert_eq!(reloaded.exhaust_nodes.len(), cfg.exhaust_nodes.len());
        assert_eq!(reloaded.intake_nodes.len(), cfg.intake_nodes.len());

        let _ = fs::remove_dir_all(&temp_root);
    }

    #[test]
    fn blocks_traversal_and_symlink_attacks_on_bundle_save_and_load() {
        let repo_assets = resolve_assets_dir();
        let cfg = load_engine_config(&repo_assets.join("engines").join("moto_155_sohc_vva.json"))
            .expect("valid sample preset");

        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0);
        let temp_root = std::env::temp_dir().join(format!(
            "engine_sim_bundle_sec_{}_{nanos}",
            std::process::id()
        ));
        let assets_dir = temp_root.join("assets");
        let engines_dir = assets_dir.join("engines");
        fs::create_dir_all(&engines_dir).expect("create engines dir");

        for bad in [
            "../evil",
            "/etc/passwd",
            r"a\b",
            "evil\0dir",
            "",
            ".hidden",
            "..",
            ".",
            "foo..bar",
        ] {
            assert!(
                resolve_safe_bundle_dir(&assets_dir, bad).is_err(),
                "resolve_safe_bundle_dir must reject {bad:?}"
            );
            assert!(
                save_bundle_in_engines_dir(&assets_dir, bad, &cfg).is_err(),
                "save_bundle_in_engines_dir must reject {bad:?}"
            );
        }

        // Invalid EngineConfig must also be rejected before writing anything.
        let mut invalid_cfg = cfg.clone();
        invalid_cfg.stroke_mm = -5.0;
        assert!(save_bundle_in_engines_dir(&assets_dir, "invalid-bundle", &invalid_cfg).is_err());
        assert!(!engines_dir.join("invalid-bundle").exists());

        #[cfg(unix)]
        {
            use std::os::unix::fs::symlink;

            // 1. Symlinked bundle directory in engines/ blocked for both save and load and listing.
            let outside_bundle = temp_root.join("outside_bundle");
            cfg.to_modular_bundle()
                .save_to_dir(&outside_bundle)
                .expect("write outside bundle");
            let linked_bundle = engines_dir.join("linked-bundle");
            symlink(&outside_bundle, &linked_bundle).expect("symlink bundle dir");
            assert!(save_bundle_in_engines_dir(&assets_dir, "linked-bundle", &cfg).is_err());
            assert!(load_engine_config(&linked_bundle).is_err());
            assert!(
                !list_engine_presets(&assets_dir)
                    .iter()
                    .any(|p| p.file_name == "linked-bundle")
            );

            // 2. Real bundle dir containing symlinked parts/ dir blocked for save and load.
            let real_with_linked_parts = engines_dir.join("poisoned-parts");
            fs::create_dir_all(&real_with_linked_parts).expect("create poisoned bundle dir");
            let outside_parts = temp_root.join("outside_parts");
            fs::create_dir_all(&outside_parts).expect("create outside parts");
            symlink(&outside_parts, real_with_linked_parts.join("parts"))
                .expect("symlink parts dir");
            assert!(save_bundle_in_engines_dir(&assets_dir, "poisoned-parts", &cfg).is_err());
            assert!(load_engine_config(&real_with_linked_parts).is_err());

            // 3. Symlinked engines/ directory blocked for bundle save.
            let outside_engines = temp_root.join("outside_engines");
            fs::create_dir_all(&outside_engines).expect("create outside engines");
            let sym_assets = temp_root.join("sym_assets");
            fs::create_dir_all(&sym_assets).expect("create sym_assets");
            symlink(&outside_engines, sym_assets.join("engines")).expect("symlink engines");
            assert!(save_bundle_in_engines_dir(&sym_assets, "escaped-bundle", &cfg).is_err());
            assert!(!outside_engines.join("escaped-bundle").exists());
        }

        let _ = fs::remove_dir_all(&temp_root);
    }
}

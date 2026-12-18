@tool
class_name LarmConstraint
extends Generic6DOFJoint3D
## 1-to-1 Hybrid port of UE5 ULarmConstraint for Godot 4.8 + Jolt Physics.
## - Auto-binds nearest RigidBody3D ancestor -> Node B, next RigidBody3D ancestor (across scenes) -> Node A.
## - Detaches nested child RigidBody3D transform inheritance at runtime (matching UE5 BeginPlay).
## - Native Jolt Generic6DOFJoint3D handles hard locks, hard limits, and the BASE implicit spring.
## - _physics_process() applies ONLY the explicit F = kx + cv DELTA force/torque for curves & asymmetric zeta.
## - Stiffness inputs are in kN/m (linear) and kN·m/rad (angular).

enum AxisMotion { LOCKED, LIMITED, FREE }

const LUT_SAMPLES := 33
const STIFFNESS_SCALE := 1000.0
const DEBUG_NODE_NAME := "_LarmDebugMesh"
const FREE_AXIS_EXTENT := 0.0
const ARC_STEP := 0.17453293
const COL_TETHER := Color(1.0, 0.9, 0.1)
const COL_TARGET := Color(0.4, 1.0, 0.15)
const COL_MARKER := Color(1.0, 0.3, 0.2)
const AXES := [Vector3.RIGHT, Vector3.UP, Vector3.BACK]
const AXIS_COLORS := [Color(1.0, 0.25, 0.25), Color(0.3, 1.0, 0.3), Color(0.35, 0.55, 1.0)]
const BOX_EDGES := [
	[0, 1, 0], [1, 2, 1], [2, 3, 0], [3, 0, 1], [4, 5, 0], [5, 6, 1],
	[6, 7, 0], [7, 4, 1], [0, 4, 2], [1, 5, 2], [2, 6, 2], [3, 7, 2],
]
const EDITOR_ONLY_PROPS := [
	"master_linear_limit", "master_angular_limit_deg",
	"master_linear_stiffness", "master_angular_stiffness",
	"master_linear_max_force",
	"master_compression_zeta", "master_rebound_zeta",
	"master_stiffness_curve", "master_damping_curve",
]

# ───────────────────────────── Bodies ─────────────────────────────
@export_group("Bodies")
@export var auto_bind_bodies := true
@export var detach_child_body_at_runtime := true
@export_tool_button("Re-bind Node A / B", "Reload") var rebind_button := _rebind_bodies

# ───────────────────────────── Master Shortcuts (Not Saved) ─────────────────────────────
@export_group("Master Limits (All Axes)")
@export_range(0.0, 5.0, 0.005, "or_greater", "suffix:m") var master_linear_limit: float:
	get: return lin_x_limit
	set(v):
		v = maxf(v, 0.0)
		var m := AxisMotion.LOCKED if v <= 0.0 else AxisMotion.LIMITED
		_batch_updating = true
		lin_x_motion = m; lin_y_motion = m; lin_z_motion = m
		lin_x_limit = v; lin_y_limit = v; lin_z_limit = v
		_batch_updating = false
		_sync_if_ready(true)

@export_range(0.0, 180.0, 0.5, "suffix:°") var master_angular_limit_deg: float:
	get: return ang_x_limit_deg
	set(v):
		v = clampf(v, 0.0, 180.0)
		var m := AxisMotion.LOCKED if v <= 0.0 else AxisMotion.LIMITED
		_batch_updating = true
		ang_x_motion = m; ang_y_motion = m; ang_z_motion = m
		ang_x_limit_deg = v; ang_y_limit_deg = v; ang_z_limit_deg = v
		_batch_updating = false
		_sync_if_ready(true)

@export_group("Master Springs & Zeta (All Axes)")
@export_range(0.0, 2000.0, 0.5, "or_greater", "suffix:kN/m") var master_linear_stiffness: float:
	get: return lin_x_stiffness
	set(v):
		v = maxf(v, 0.0)
		_batch_updating = true
		lin_x_spring = v > 0.0; lin_y_spring = v > 0.0; lin_z_spring = v > 0.0
		lin_x_stiffness = v; lin_y_stiffness = v; lin_z_stiffness = v
		_batch_updating = false
		_sync_if_ready(true)

@export_range(0.0, 500.0, 0.1, "or_greater", "suffix:kN·m/rad") var master_angular_stiffness: float:
	get: return ang_x_stiffness
	set(v):
		v = maxf(v, 0.0)
		_batch_updating = true
		ang_x_spring = v > 0.0; ang_y_spring = v > 0.0; ang_z_spring = v > 0.0
		ang_x_stiffness = v; ang_y_stiffness = v; ang_z_stiffness = v
		_batch_updating = false
		_sync_if_ready(true)

@export_range(0.0, 1000.0, 1.0, "or_greater", "suffix:kN") var master_linear_max_force: float:
	get: return lin_x_max_force
	set(v):
		v = maxf(v, 0.0)
		_batch_updating = true
		lin_x_max_force = v; lin_y_max_force = v; lin_z_max_force = v
		_batch_updating = false
		_sync_if_ready(true)

@export_range(0.0, 3.0, 0.01, "or_greater") var master_compression_zeta: float:
	get: return lin_x_comp_zeta
	set(v):
		v = maxf(v, 0.0)
		_batch_updating = true
		lin_x_comp_zeta = v; lin_y_comp_zeta = v; lin_z_comp_zeta = v
		ang_x_comp_zeta = v; ang_y_comp_zeta = v; ang_z_comp_zeta = v
		_batch_updating = false
		_sync_if_ready(true)

@export_range(0.0, 3.0, 0.01, "or_greater") var master_rebound_zeta: float:
	get: return lin_x_reb_zeta
	set(v):
		v = maxf(v, 0.0)
		_batch_updating = true
		lin_x_reb_zeta = v; lin_y_reb_zeta = v; lin_z_reb_zeta = v
		ang_x_reb_zeta = v; ang_y_reb_zeta = v; ang_z_reb_zeta = v
		_batch_updating = false
		_sync_if_ready(true)

@export var master_stiffness_curve: Curve:
	get: return lin_y_stiffness_curve
	set(v):
		_batch_updating = true
		lin_x_stiffness_curve = v; lin_y_stiffness_curve = v; lin_z_stiffness_curve = v
		ang_x_stiffness_curve = v; ang_y_stiffness_curve = v; ang_z_stiffness_curve = v
		_batch_updating = false
		_sync_if_ready(true)

@export var master_damping_curve: Curve:
	get: return lin_y_damping_curve
	set(v):
		_batch_updating = true
		lin_x_damping_curve = v; lin_y_damping_curve = v; lin_z_damping_curve = v
		ang_x_damping_curve = v; ang_y_damping_curve = v; ang_z_damping_curve = v
		_batch_updating = false
		_sync_if_ready(true)

# ───────────────────────────── Linear Axes ─────────────────────────────
@export_group("Linear X")
@export var lin_x_motion: AxisMotion = AxisMotion.LOCKED:
	set(v): lin_x_motion = v; _sync_if_ready()
@export_range(0.0, 5.0, 0.005, "or_greater", "suffix:m") var lin_x_limit := 0.0:
	set(v): lin_x_limit = maxf(0.0, v); _sync_if_ready()
@export var lin_x_spring := false:
	set(v): lin_x_spring = v; _sync_if_ready()
@export_range(0.0, 2000.0, 0.5, "or_greater", "suffix:kN/m") var lin_x_stiffness := 40.0:
	set(v): lin_x_stiffness = maxf(0.0, v); _sync_if_ready()
@export_range(0.0, 3.0, 0.01, "or_greater") var lin_x_comp_zeta := 0.7:
	set(v): lin_x_comp_zeta = maxf(0.0, v); _sync_if_ready()
@export_range(0.0, 3.0, 0.01, "or_greater") var lin_x_reb_zeta := 1.1:
	set(v): lin_x_reb_zeta = maxf(0.0, v); _sync_if_ready()
@export_range(0.0, 1000.0, 1.0, "or_greater", "suffix:kN") var lin_x_max_force := 0.0:
	set(v): lin_x_max_force = maxf(0.0, v); _sync_if_ready()
@export var lin_x_stiffness_curve: Curve:
	set(v): lin_x_stiffness_curve = v; _sync_if_ready()
@export var lin_x_damping_curve: Curve:
	set(v): lin_x_damping_curve = v; _sync_if_ready()

@export_group("Linear Y (Suspension Vertical in Godot)")
@export var lin_y_motion: AxisMotion = AxisMotion.LIMITED:
	set(v): lin_y_motion = v; _sync_if_ready()
@export_range(0.0, 5.0, 0.005, "or_greater", "suffix:m") var lin_y_limit := 0.30:
	set(v): lin_y_limit = maxf(0.0, v); _sync_if_ready()
@export var lin_y_spring := true:
	set(v): lin_y_spring = v; _sync_if_ready()
@export_range(0.0, 2000.0, 0.5, "or_greater", "suffix:kN/m") var lin_y_stiffness := 40.0:
	set(v): lin_y_stiffness = maxf(0.0, v); _sync_if_ready()
@export_range(0.0, 3.0, 0.01, "or_greater") var lin_y_comp_zeta := 0.7:
	set(v): lin_y_comp_zeta = maxf(0.0, v); _sync_if_ready()
@export_range(0.0, 3.0, 0.01, "or_greater") var lin_y_reb_zeta := 1.1:
	set(v): lin_y_reb_zeta = maxf(0.0, v); _sync_if_ready()
@export_range(0.0, 1000.0, 1.0, "or_greater", "suffix:kN") var lin_y_max_force := 0.0:
	set(v): lin_y_max_force = maxf(0.0, v); _sync_if_ready()
@export var lin_y_stiffness_curve: Curve:
	set(v): lin_y_stiffness_curve = v; _sync_if_ready()
@export var lin_y_damping_curve: Curve:
	set(v): lin_y_damping_curve = v; _sync_if_ready()

@export_group("Linear Z")
@export var lin_z_motion: AxisMotion = AxisMotion.LOCKED:
	set(v): lin_z_motion = v; _sync_if_ready()
@export_range(0.0, 5.0, 0.005, "or_greater", "suffix:m") var lin_z_limit := 0.0:
	set(v): lin_z_limit = maxf(0.0, v); _sync_if_ready()
@export var lin_z_spring := false:
	set(v): lin_z_spring = v; _sync_if_ready()
@export_range(0.0, 2000.0, 0.5, "or_greater", "suffix:kN/m") var lin_z_stiffness := 40.0:
	set(v): lin_z_stiffness = maxf(0.0, v); _sync_if_ready()
@export_range(0.0, 3.0, 0.01, "or_greater") var lin_z_comp_zeta := 0.7:
	set(v): lin_z_comp_zeta = maxf(0.0, v); _sync_if_ready()
@export_range(0.0, 3.0, 0.01, "or_greater") var lin_z_reb_zeta := 1.1:
	set(v): lin_z_reb_zeta = maxf(0.0, v); _sync_if_ready()
@export_range(0.0, 1000.0, 1.0, "or_greater", "suffix:kN") var lin_z_max_force := 0.0:
	set(v): lin_z_max_force = maxf(0.0, v); _sync_if_ready()
@export var lin_z_stiffness_curve: Curve:
	set(v): lin_z_stiffness_curve = v; _sync_if_ready()
@export var lin_z_damping_curve: Curve:
	set(v): lin_z_damping_curve = v; _sync_if_ready()

@export_group("Linear Target")
@export var linear_target_pos := Vector3.ZERO:
	set(v): linear_target_pos = v; _sync_if_ready()

# ───────────────────────────── Angular Axes ─────────────────────────────
@export_group("Angular X (Pitch / Twist)")
@export var ang_x_motion: AxisMotion = AxisMotion.LOCKED:
	set(v): ang_x_motion = v; _sync_if_ready()
@export_range(0.0, 180.0, 0.5, "suffix:°") var ang_x_limit_deg := 0.0:
	set(v): ang_x_limit_deg = clampf(v, 0.0, 180.0); _sync_if_ready()
@export var ang_x_spring := false:
	set(v): ang_x_spring = v; _sync_if_ready()
@export_range(0.0, 500.0, 0.1, "or_greater", "suffix:kN·m/rad") var ang_x_stiffness := 5.0:
	set(v): ang_x_stiffness = maxf(0.0, v); _sync_if_ready()
@export_range(0.0, 3.0, 0.01, "or_greater") var ang_x_comp_zeta := 0.7:
	set(v): ang_x_comp_zeta = maxf(0.0, v); _sync_if_ready()
@export_range(0.0, 3.0, 0.01, "or_greater") var ang_x_reb_zeta := 1.1:
	set(v): ang_x_reb_zeta = maxf(0.0, v); _sync_if_ready()
@export_range(0.0, 1000.0, 1.0, "or_greater", "suffix:kN·m") var ang_x_max_torque := 0.0:
	set(v): ang_x_max_torque = maxf(0.0, v); _sync_if_ready()
@export var ang_x_stiffness_curve: Curve:
	set(v): ang_x_stiffness_curve = v; _sync_if_ready()
@export var ang_x_damping_curve: Curve:
	set(v): ang_x_damping_curve = v; _sync_if_ready()

@export_group("Angular Y (Yaw)")
@export var ang_y_motion: AxisMotion = AxisMotion.LOCKED:
	set(v): ang_y_motion = v; _sync_if_ready()
@export_range(0.0, 180.0, 0.5, "suffix:°") var ang_y_limit_deg := 0.0:
	set(v): ang_y_limit_deg = clampf(v, 0.0, 180.0); _sync_if_ready()
@export var ang_y_spring := false:
	set(v): ang_y_spring = v; _sync_if_ready()
@export_range(0.0, 500.0, 0.1, "or_greater", "suffix:kN·m/rad") var ang_y_stiffness := 5.0:
	set(v): ang_y_stiffness = maxf(0.0, v); _sync_if_ready()
@export_range(0.0, 3.0, 0.01, "or_greater") var ang_y_comp_zeta := 0.7:
	set(v): ang_y_comp_zeta = maxf(0.0, v); _sync_if_ready()
@export_range(0.0, 3.0, 0.01, "or_greater") var ang_y_reb_zeta := 1.1:
	set(v): ang_y_reb_zeta = maxf(0.0, v); _sync_if_ready()
@export_range(0.0, 1000.0, 1.0, "or_greater", "suffix:kN·m") var ang_y_max_torque := 0.0:
	set(v): ang_y_max_torque = maxf(0.0, v); _sync_if_ready()
@export var ang_y_stiffness_curve: Curve:
	set(v): ang_y_stiffness_curve = v; _sync_if_ready()
@export var ang_y_damping_curve: Curve:
	set(v): ang_y_damping_curve = v; _sync_if_ready()

@export_group("Angular Z (Roll / Axle Articulation)")
@export var ang_z_motion: AxisMotion = AxisMotion.LIMITED:
	set(v): ang_z_motion = v; _sync_if_ready()
@export_range(0.0, 180.0, 0.5, "suffix:°") var ang_z_limit_deg := 15.0:
	set(v): ang_z_limit_deg = clampf(v, 0.0, 180.0); _sync_if_ready()
@export var ang_z_spring := false:
	set(v): ang_z_spring = v; _sync_if_ready()
@export_range(0.0, 500.0, 0.1, "or_greater", "suffix:kN·m/rad") var ang_z_stiffness := 5.0:
	set(v): ang_z_stiffness = maxf(0.0, v); _sync_if_ready()
@export_range(0.0, 3.0, 0.01, "or_greater") var ang_z_comp_zeta := 0.7:
	set(v): ang_z_comp_zeta = maxf(0.0, v); _sync_if_ready()
@export_range(0.0, 3.0, 0.01, "or_greater") var ang_z_reb_zeta := 1.1:
	set(v): ang_z_reb_zeta = maxf(0.0, v); _sync_if_ready()
@export_range(0.0, 1000.0, 1.0, "or_greater", "suffix:kN·m") var ang_z_max_torque := 0.0:
	set(v): ang_z_max_torque = maxf(0.0, v); _sync_if_ready()
@export var ang_z_stiffness_curve: Curve:
	set(v): ang_z_stiffness_curve = v; _sync_if_ready()
@export var ang_z_damping_curve: Curve:
	set(v): ang_z_damping_curve = v; _sync_if_ready()

# ───────────────────────────── Debug Visualizer ─────────────────────────────
@export_group("Debug")
@export var show_debug_in_editor := true
@export var hidden_in_game := true
@export_range(0.002, 0.15, 0.001, "or_greater", "suffix:m") var linear_line_thickness := 0.015
@export_range(0.002, 0.15, 0.001, "or_greater", "suffix:m") var angular_line_thickness := 0.01
@export_range(0.1, 3.0, 0.05, "or_greater", "suffix:m") var angular_arc_radius := 0.85
@export_range(0.01, 0.5, 0.005, "or_greater", "suffix:m") var target_diamond_size := 0.08

# ───────────────────────────── Runtime State ─────────────────────────────
var _body_a: RigidBody3D
var _body_b: RigidBody3D
var _last_node_a := NodePath()
var _last_node_b := NodePath()
var _frame_in_a := Transform3D.IDENTITY
var _frame_in_b := Transform3D.IDENTITY

var _lin_data: Array[Dictionary] = []
var _ang_data: Array[Dictionary] = []
var _needs_delta_callback := false
var _inertia_synced := false
var _batch_updating := false
var _inspector_dirty := false

var _debug_mesh: MeshInstance3D
var _imm: ImmediateMesh
var _last_sig: Array = []


# ───────────────────────────── Lifecycle & Cross-Scene Binding ─────────────────────────────

func _enter_tree() -> void:
	_bind_bodies(false)


func _ready() -> void:
	_bind_bodies(false)
	_resolve_bodies()

	if Engine.is_editor_hint():
		set_physics_process(false)
		push_settings_to_jolt()
		return

	if not is_instance_valid(_body_a) or not is_instance_valid(_body_b):
		push_warning("LarmConstraint '%s': Missing Node A (%s) or Node B (%s)." % [name, str(node_a), str(node_b)])
		set_physics_process(false)
		return

	if detach_child_body_at_runtime and _body_a.is_ancestor_of(_body_b) and not _body_b.top_level:
		var saved_xform := _body_b.global_transform
		_body_b.top_level = true
		_body_b.global_transform = saved_xform

	_frame_in_a = _body_a.global_transform.affine_inverse() * global_transform
	_frame_in_b = _body_b.global_transform.affine_inverse() * global_transform
	_inertia_synced = false
	push_settings_to_jolt()
	set_physics_process(true)


func _exit_tree() -> void:
	if is_instance_valid(_debug_mesh):
		_debug_mesh.queue_free()
	_debug_mesh = null
	_imm = null
	_last_sig = []


func _validate_property(property: Dictionary) -> void:
	if str(property.name) in EDITOR_ONLY_PROPS:
		property.usage &= ~PROPERTY_USAGE_STORAGE


func _bind_bodies(force: bool) -> void:
	if not (force or auto_bind_bodies) or not is_inside_tree():
		return
	var found: Array[RigidBody3D] = []
	var cur := get_parent()
	while cur and found.size() < 2:
		if cur is RigidBody3D:
			found.append(cur as RigidBody3D)
		cur = cur.get_parent()
	var b_invalid := node_b.is_empty() or not is_instance_valid(_body_from_path(node_b))
	var a_invalid := node_a.is_empty() or not is_instance_valid(_body_from_path(node_a))
	if found.size() >= 1 and (force or b_invalid):
		node_b = get_path_to(found[0])
	if found.size() >= 2 and (force or a_invalid):
		node_a = get_path_to(found[1])


func _rebind_bodies() -> void:
	_bind_bodies(true)
	_resolve_bodies()
	push_settings_to_jolt()
	_last_sig = []
	_inspector_dirty = true


func _sync_if_ready(mark_inspector_dirty := false) -> void:
	if _batch_updating or not is_node_ready():
		return
	push_settings_to_jolt()
	_last_sig = []
	if mark_inspector_dirty and Engine.is_editor_hint():
		_inspector_dirty = true
	if not Engine.is_editor_hint():
		set_physics_process(_needs_delta_callback or not _inertia_synced)


func _resolve_bodies() -> void:
	_body_a = _body_from_path(node_a)
	_body_b = _body_from_path(node_b)
	_last_node_a = node_a
	_last_node_b = node_b


func _body_from_path(path: NodePath) -> RigidBody3D:
	if path.is_empty() or not is_inside_tree():
		return null
	return get_node_or_null(path) as RigidBody3D


# ───────────────────────────── Push Base Settings to Jolt ─────────────────────────────

func push_settings_to_jolt() -> void:
	_resolve_bodies()
	_lin_data.clear()
	_ang_data.clear()
	_needs_delta_callback = false

	var eff_mass := _effective_mass()
	var lin_cfg := [
		[lin_x_motion, lin_x_limit, lin_x_spring, lin_x_stiffness, lin_x_comp_zeta, lin_x_reb_zeta, lin_x_max_force, lin_x_stiffness_curve, lin_x_damping_curve],
		[lin_y_motion, lin_y_limit, lin_y_spring, lin_y_stiffness, lin_y_comp_zeta, lin_y_reb_zeta, lin_y_max_force, lin_y_stiffness_curve, lin_y_damping_curve],
		[lin_z_motion, lin_z_limit, lin_z_spring, lin_z_stiffness, lin_z_comp_zeta, lin_z_reb_zeta, lin_z_max_force, lin_z_stiffness_curve, lin_z_damping_curve],
	]

	for i in 3:
		var c: Array = lin_cfg[i]
		var motion: AxisMotion = c[0]
		var lim: float = c[1]
		var spring_on: bool = c[2] and motion != AxisMotion.LOCKED
		var base_k: float = c[3] * STIFFNESS_SCALE
		var comp_z: float = c[4]
		var reb_z: float = c[5]
		var max_f: float = c[6] * STIFFNESS_SCALE
		var k_lut := _bake_curve(c[7])
		var c_lut := _bake_curve(c[8])

		if motion == AxisMotion.LOCKED:
			_set_flag(i, FLAG_ENABLE_LINEAR_LIMIT, true)
			_set_param(i, PARAM_LINEAR_LOWER_LIMIT, 0.0)
			_set_param(i, PARAM_LINEAR_UPPER_LIMIT, 0.0)
			_set_flag(i, FLAG_ENABLE_LINEAR_SPRING, false)
		elif motion == AxisMotion.LIMITED:
			_set_flag(i, FLAG_ENABLE_LINEAR_LIMIT, true)
			_set_param(i, PARAM_LINEAR_LOWER_LIMIT, -lim)
			_set_param(i, PARAM_LINEAR_UPPER_LIMIT, lim)
		else:
			_set_flag(i, FLAG_ENABLE_LINEAR_LIMIT, false)

		var comp_c := _zeta_to_damping(comp_z, base_k, eff_mass)
		var reb_c := _zeta_to_damping(reb_z, base_k, eff_mass)
		var base_c := 0.5 * (comp_c + reb_c)

		_set_flag(i, FLAG_ENABLE_LINEAR_SPRING, spring_on)
		if spring_on:
			_set_param(i, PARAM_LINEAR_SPRING_STIFFNESS, base_k)
			_set_param(i, PARAM_LINEAR_SPRING_DAMPING, base_c)
			_set_param(i, PARAM_LINEAR_SPRING_EQUILIBRIUM_POINT, linear_target_pos[i])

		var needs_cb := spring_on and (not is_equal_approx(comp_z, reb_z) or k_lut.size() > 0 or c_lut.size() > 0)
		if needs_cb:
			_needs_delta_callback = true

		_lin_data.append({
			"active": needs_cb, "limited": motion == AxisMotion.LIMITED, "limit": lim,
			"base_k": base_k, "base_c": base_c, "comp_c": comp_c, "reb_c": reb_c,
			"max_force": max_f, "k_lut": k_lut, "c_lut": c_lut,
		})

	var ang_cfg := [
		[ang_x_motion, ang_x_limit_deg, ang_x_spring, ang_x_stiffness, ang_x_comp_zeta, ang_x_reb_zeta, ang_x_max_torque, ang_x_stiffness_curve, ang_x_damping_curve],
		[ang_y_motion, ang_y_limit_deg, ang_y_spring, ang_y_stiffness, ang_y_comp_zeta, ang_y_reb_zeta, ang_y_max_torque, ang_y_stiffness_curve, ang_y_damping_curve],
		[ang_z_motion, ang_z_limit_deg, ang_z_spring, ang_z_stiffness, ang_z_comp_zeta, ang_z_reb_zeta, ang_z_max_torque, ang_z_stiffness_curve, ang_z_damping_curve],
	]

	var frame_a_basis := global_basis.orthonormalized()
	for i in 3:
		var c: Array = ang_cfg[i]
		var motion: AxisMotion = c[0]
		var lim_rad: float = deg_to_rad(c[1])
		var spring_on: bool = c[2] and motion != AxisMotion.LOCKED
		var base_k: float = c[3] * STIFFNESS_SCALE
		var comp_z: float = c[4]
		var reb_z: float = c[5]
		var max_t: float = c[6] * STIFFNESS_SCALE
		var k_lut := _bake_curve(c[7])
		var c_lut := _bake_curve(c[8])

		if motion == AxisMotion.LOCKED:
			_set_flag(i, FLAG_ENABLE_ANGULAR_LIMIT, true)
			_set_param(i, PARAM_ANGULAR_LOWER_LIMIT, 0.0)
			_set_param(i, PARAM_ANGULAR_UPPER_LIMIT, 0.0)
			_set_flag(i, FLAG_ENABLE_ANGULAR_SPRING, false)
		elif motion == AxisMotion.LIMITED:
			_set_flag(i, FLAG_ENABLE_ANGULAR_LIMIT, true)
			_set_param(i, PARAM_ANGULAR_LOWER_LIMIT, -lim_rad)
			_set_param(i, PARAM_ANGULAR_UPPER_LIMIT, lim_rad)
		else:
			_set_flag(i, FLAG_ENABLE_ANGULAR_LIMIT, false)

		var eff_i := _effective_inertia(frame_a_basis * AXES[i])
		var comp_c := _zeta_to_damping(comp_z, base_k, eff_i)
		var reb_c := _zeta_to_damping(reb_z, base_k, eff_i)
		var base_c := 0.5 * (comp_c + reb_c)

		_set_flag(i, FLAG_ENABLE_ANGULAR_SPRING, spring_on)
		if spring_on:
			_set_param(i, PARAM_ANGULAR_SPRING_STIFFNESS, base_k)
			_set_param(i, PARAM_ANGULAR_SPRING_DAMPING, base_c)
			_set_param(i, PARAM_ANGULAR_SPRING_EQUILIBRIUM_POINT, 0.0)

		var needs_cb := spring_on and (not is_equal_approx(comp_z, reb_z) or k_lut.size() > 0 or c_lut.size() > 0)
		if needs_cb:
			_needs_delta_callback = true

		_ang_data.append({
			"active": needs_cb, "limited": motion == AxisMotion.LIMITED, "limit": lim_rad,
			"base_k": base_k, "base_c": base_c, "comp_c": comp_c, "reb_c": reb_c,
			"max_torque": max_t, "k_lut": k_lut, "c_lut": c_lut,
		})


# ───────────────────────────── Explicit Delta Force Callback ─────────────────────────────

func _physics_process(delta: float) -> void:
	if not is_instance_valid(_body_a) or not is_instance_valid(_body_b):
		return
	if not _inertia_synced:
		_inertia_synced = true
		push_settings_to_jolt()
		if not _needs_delta_callback:
			set_physics_process(false)
			return
	if _body_a.sleeping and _body_b.sleeping:
		return

	var frame_a := (_body_a.global_transform * _frame_in_a).orthonormalized()
	var frame_b := (_body_b.global_transform * _frame_in_b).orthonormalized()
	var inv_rot_a := frame_a.basis.inverse()

	var anchor_a := frame_a.origin
	var anchor_b := frame_b.origin
	var rel_pos := inv_rot_a * (anchor_b - anchor_a)
	var rel_vel := inv_rot_a * (_point_velocity(_body_b, anchor_b) - _point_velocity(_body_a, anchor_a))
	var max_stable_f := (_effective_mass() / maxf(delta, 1e-4)) * 50.0

	var delta_force_local := Vector3.ZERO
	for i in 3:
		var ax: Dictionary = _lin_data[i]
		if not ax["active"]:
			continue
		var pos_cur: float = rel_pos[i]
		var vel_rel: float = rel_vel[i]
		var err: float = linear_target_pos[i] - pos_cur
		var norm_x := clampf(absf(pos_cur) / ax["limit"], 0.0, 1.0) if (ax["limited"] and ax["limit"] > 1e-5) else 0.0
		var k_mult := _eval_lut(ax["k_lut"], norm_x)
		var c_mult := _eval_lut(ax["c_lut"], norm_x)
		var eff_c: float = (ax["comp_c"] if (pos_cur * vel_rel) > 0.0 else ax["reb_c"]) * c_mult
		var df: float = (k_mult - 1.0) * ax["base_k"] * err + (eff_c - ax["base_c"]) * (-vel_rel)
		var cap: float = ax["max_force"] if ax["max_force"] > 0.0 else max_stable_f
		delta_force_local[i] = clampf(df, -cap, cap)

	if delta_force_local.length_squared() > 1e-6:
		var df_world := frame_a.basis * delta_force_local
		_body_b.apply_force(df_world, anchor_b - _body_b.global_position)
		if not _body_a.freeze:
			_body_a.apply_force(-df_world, anchor_a - _body_a.global_position)

	var rel_q := (frame_a.basis.get_rotation_quaternion().inverse() * frame_b.basis.get_rotation_quaternion()).normalized()
	if rel_q.w < 0.0:
		rel_q = -rel_q
	var rel_angle := rel_q.get_angle()
	var rel_angle_vec := (rel_q.get_axis() * rel_angle) if rel_angle > 1e-6 else Vector3.ZERO
	var rel_ang_vel := inv_rot_a * (_body_b.angular_velocity - _body_a.angular_velocity)

	var delta_torque_local := Vector3.ZERO
	for i in 3:
		var ax: Dictionary = _ang_data[i]
		if not ax["active"]:
			continue
		var ang_cur: float = rel_angle_vec[i]
		var ang_vel_rel: float = rel_ang_vel[i]
		var norm_x := clampf(absf(ang_cur) / ax["limit"], 0.0, 1.0) if (ax["limited"] and ax["limit"] > 1e-5) else 0.0
		var k_mult := _eval_lut(ax["k_lut"], norm_x)
		var c_mult := _eval_lut(ax["c_lut"], norm_x)
		var eff_c: float = (ax["comp_c"] if (ang_cur * ang_vel_rel) > 0.0 else ax["reb_c"]) * c_mult
		var dt: float = (k_mult - 1.0) * ax["base_k"] * (-ang_cur) + (eff_c - ax["base_c"]) * (-ang_vel_rel)
		if ax["max_torque"] > 0.0:
			dt = clampf(dt, -ax["max_torque"], ax["max_torque"])
		delta_torque_local[i] = dt

	if delta_torque_local.length_squared() > 1e-6:
		var dt_world := frame_a.basis * delta_torque_local
		_body_b.apply_torque(dt_world)
		if not _body_a.freeze:
			_body_a.apply_torque(-dt_world)


# ───────────────────────────── Thick-Line Visualizer + Target Diamond ─────────────────────────────

func _process(_delta: float) -> void:
	var in_editor := Engine.is_editor_hint()
	if in_editor and _inspector_dirty and not Input.is_mouse_button_pressed(MOUSE_BUTTON_LEFT):
		_inspector_dirty = false
		notify_property_list_changed()

	var want := show_debug_in_editor if in_editor else (not hidden_in_game and OS.is_debug_build())
	if not want:
		if is_instance_valid(_debug_mesh):
			_debug_mesh.visible = false
		return
	if in_editor and (node_a != _last_node_a or node_b != _last_node_b):
		_resolve_bodies()
	_update_visualizer(in_editor)


func _ensure_visualizer() -> void:
	if is_instance_valid(_debug_mesh) and _imm:
		return
	var stale := get_node_or_null(DEBUG_NODE_NAME)
	if stale:
		stale.free()
	_imm = ImmediateMesh.new()
	var mat := StandardMaterial3D.new()
	mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	mat.vertex_color_use_as_albedo = true
	mat.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	mat.no_depth_test = true
	mat.depth_draw_mode = BaseMaterial3D.DEPTH_DRAW_DISABLED
	mat.cull_mode = BaseMaterial3D.CULL_DISABLED
	mat.render_priority = 127

	_debug_mesh = MeshInstance3D.new()
	_debug_mesh.name = DEBUG_NODE_NAME
	_debug_mesh.mesh = _imm
	_debug_mesh.material_override = mat
	_debug_mesh.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	_debug_mesh.extra_cull_margin = 16384.0
	_debug_mesh.top_level = true
	add_child(_debug_mesh, false, Node.INTERNAL_MODE_BACK)
	_last_sig = []


func _update_visualizer(in_editor: bool) -> void:
	_ensure_visualizer()
	_debug_mesh.visible = true

	var frame := global_transform.orthonormalized() if in_editor else (_body_a.global_transform * _frame_in_a).orthonormalized() if is_instance_valid(_body_a) else global_transform.orthonormalized()
	if _debug_mesh.global_transform != frame:
		_debug_mesh.global_transform = frame

	var lo := Vector3.ZERO
	var hi := Vector3.ZERO
	var lin_free := Vector3.ZERO
	var alo := Vector3.ZERO
	var ahi := Vector3.ZERO
	var ang_free := Vector3.ZERO
	for i in 3:
		if _get_flag(i, FLAG_ENABLE_LINEAR_LIMIT):
			lo[i] = _get_param(i, PARAM_LINEAR_LOWER_LIMIT)
			hi[i] = _get_param(i, PARAM_LINEAR_UPPER_LIMIT)
		else:
			lo[i] = -FREE_AXIS_EXTENT; hi[i] = FREE_AXIS_EXTENT; lin_free[i] = 1.0
		if _get_flag(i, FLAG_ENABLE_ANGULAR_LIMIT):
			alo[i] = _get_param(i, PARAM_ANGULAR_LOWER_LIMIT)
			ahi[i] = _get_param(i, PARAM_ANGULAR_UPPER_LIMIT)
		else:
			alo[i] = -PI; ahi[i] = PI; ang_free[i] = 1.0

	var show_target := (
		(lin_x_motion != AxisMotion.LOCKED and lin_x_spring)
		or (lin_y_motion != AxisMotion.LOCKED and lin_y_spring)
		or (lin_z_motion != AxisMotion.LOCKED and lin_z_spring)
		or not linear_target_pos.is_zero_approx()
	)

	var tether_a := _debug_mesh.to_local(_body_a.global_position) if is_instance_valid(_body_a) else Vector3.INF
	var tether_b := _debug_mesh.to_local(_body_b.global_position) if is_instance_valid(_body_b) else Vector3.INF
	var marker := _debug_mesh.to_local((_body_b.global_transform * _frame_in_b).origin) if (not in_editor and is_instance_valid(_body_b)) else Vector3.INF

	var sig := [lo, hi, lin_free, alo, ahi, ang_free, tether_a, tether_b, marker,
			linear_line_thickness, angular_line_thickness, angular_arc_radius,
			show_target, linear_target_pos, target_diamond_size]
	if sig == _last_sig:
		return
	_last_sig = sig
	_rebuild_mesh(sig)


func _rebuild_mesh(d: Array) -> void:
	var lo: Vector3 = d[0]; var hi: Vector3 = d[1]; var lin_free: Vector3 = d[2]
	var alo: Vector3 = d[3]; var ahi: Vector3 = d[4]; var ang_free: Vector3 = d[5]
	var tether_a: Vector3 = d[6]; var tether_b: Vector3 = d[7]; var marker: Vector3 = d[8]
	var w_lin: float = d[9]; var w_ang: float = d[10]
	var show_target: bool = d[12]; var target_pos: Vector3 = d[13]; var diamond_r: float = d[14]

	_imm.clear_surfaces()
	_imm.surface_begin(Mesh.PRIMITIVE_TRIANGLES)

	var c := [
		Vector3(lo.x, lo.y, lo.z), Vector3(hi.x, lo.y, lo.z),
		Vector3(hi.x, hi.y, lo.z), Vector3(lo.x, hi.y, lo.z),
		Vector3(lo.x, lo.y, hi.z), Vector3(hi.x, lo.y, hi.z),
		Vector3(hi.x, hi.y, hi.z), Vector3(lo.x, hi.y, hi.z),
	]

	for i in 3:
		_thick_line(-AXES[i] * 0.2, AXES[i] * 0.2, AXIS_COLORS[i], w_ang)

	for e in BOX_EDGES:
		var col: Color = _dim(AXIS_COLORS[e[2]]) if lin_free[e[2]] > 0.5 else AXIS_COLORS[e[2]]
		_thick_line(c[e[0]], c[e[1]], col, w_lin)

	for i in 3:
		if not is_equal_approx(alo[i], ahi[i]):
			_draw_arc(i, alo[i], ahi[i], ang_free[i] > 0.5, w_ang)

	if show_target:
		_thick_line(Vector3.ZERO, target_pos, COL_TARGET, w_ang * 0.7)
		_draw_diamond(target_pos, diamond_r, COL_TARGET, w_ang * 0.9)

	if tether_a.is_finite():
		_thick_line(Vector3.ZERO, tether_a, COL_TETHER, w_ang * 0.85)
	if tether_b.is_finite():
		_thick_line(Vector3.ZERO, tether_b, COL_TETHER, w_ang * 0.85)

	_imm.surface_end()

	if marker.is_finite():
		_imm.surface_begin(Mesh.PRIMITIVE_LINES)
		_imm.surface_set_color(COL_MARKER)
		for axis in AXES:
			_imm.surface_add_vertex(marker - axis * 0.08)
			_imm.surface_add_vertex(marker + axis * 0.08)
		_imm.surface_end()


func _draw_diamond(center: Vector3, r: float, col: Color, w: float) -> void:
	var px := center + Vector3(r, 0.0, 0.0); var nx := center - Vector3(r, 0.0, 0.0)
	var py := center + Vector3(0.0, r, 0.0); var ny := center - Vector3(0.0, r, 0.0)
	var pz := center + Vector3(0.0, 0.0, r); var nz := center - Vector3(0.0, 0.0, r)
	for pair in [[px, py], [py, nx], [nx, ny], [ny, px], [pz, px], [pz, nx], [pz, py], [pz, ny], [nz, px], [nz, nx], [nz, py], [nz, ny]]:
		_thick_line(pair[0], pair[1], col, w)


func _arc_radius(i: int) -> float:
	return angular_arc_radius + 0.08 * i


func _arc_points(i: int, lo: float, hi: float) -> PackedVector3Array:
	var axis: Vector3 = AXES[i]
	var ref: Vector3 = AXES[(i + 1) % 3]
	var r := _arc_radius(i)
	var steps := maxi(2, ceili((hi - lo) / ARC_STEP))
	var pts := PackedVector3Array()
	for s in range(steps + 1):
		pts.append(Basis(axis, lerpf(lo, hi, float(s) / steps)) * ref * r)
	return pts


func _draw_arc(i: int, lo: float, hi: float, free: bool, w: float) -> void:
	var axis: Vector3 = AXES[i]; var ref: Vector3 = AXES[(i + 1) % 3]; var r := _arc_radius(i)
	var col: Color = _dim(AXIS_COLORS[i]) if free else AXIS_COLORS[i]
	var pts := _arc_points(i, lo, hi)
	for k in range(pts.size() - 1):
		_thick_line(pts[k], pts[k + 1], col, w)
	if not free:
		for ang in [lo, hi]:
			var dir: Vector3 = Basis(axis, ang) * ref
			_thick_line(dir * r * 0.8, dir * r * 1.1, col, w)
		_thick_line(ref * r * 0.92, ref * r * 1.04, col, w * 0.7)


func _dim(col: Color) -> Color:
	var g := col.lerp(Color(0.5, 0.5, 0.5), 0.5)
	g.a = 0.45
	return g


func _thick_line(a: Vector3, b: Vector3, col: Color, w: float) -> void:
	var d := b - a
	if d.length_squared() < 1e-10:
		return
	var dir := d.normalized()
	var seed_up := Vector3.UP if absf(dir.dot(Vector3.UP)) < 0.99 else Vector3.RIGHT
	var u := dir.cross(seed_up).normalized() * w
	var v := dir.cross(u).normalized() * w
	var offs := [u + v, v - u, -u - v, u - v]
	_imm.surface_set_color(col)
	for k in 4:
		var n := (k + 1) % 4
		_imm.surface_add_vertex(a + offs[k]); _imm.surface_add_vertex(a + offs[n]); _imm.surface_add_vertex(b + offs[n])
		_imm.surface_add_vertex(a + offs[k]); _imm.surface_add_vertex(b + offs[n]); _imm.surface_add_vertex(b + offs[k])


# ───────────────────────────── Math & Curve Helpers ─────────────────────────────

func _bake_curve(curve: Curve) -> PackedFloat32Array:
	var lut := PackedFloat32Array()
	if not curve or curve.point_count == 0:
		return lut
	lut.resize(LUT_SAMPLES)
	for i in LUT_SAMPLES:
		lut[i] = curve.sample_baked(float(i) / float(LUT_SAMPLES - 1))
	return lut


func _eval_lut(lut: PackedFloat32Array, norm_x: float) -> float:
	if lut.is_empty():
		return 1.0
	var f := clampf(norm_x, 0.0, 1.0) * float(LUT_SAMPLES - 1)
	var i0 := int(floorf(f))
	return lerpf(lut[i0], lut[mini(i0 + 1, LUT_SAMPLES - 1)], f - float(i0))


func _zeta_to_damping(zeta: float, k: float, m: float) -> float:
	if k <= 0.0 or m <= 0.0:
		return zeta * 2.0 * sqrt(maxf(m, 1.0))
	return zeta * 2.0 * sqrt(k * m)


func _effective_mass() -> float:
	var ma := _body_a.mass if (is_instance_valid(_body_a) and not _body_a.freeze) else 0.0
	var mb := _body_b.mass if (is_instance_valid(_body_b) and not _body_b.freeze) else 0.0
	if ma > 0.0 and mb > 0.0:
		return (ma * mb) / (ma + mb)
	return maxf(maxf(ma, mb), 1.0)


func _effective_inertia(axis_world: Vector3) -> float:
	if Engine.is_editor_hint() or not Engine.is_in_physics_frame():
		return _effective_mass()
	var n := axis_world.normalized()
	var ia := 0.0
	var ib := 0.0
	if is_instance_valid(_body_a) and not _body_a.freeze:
		var sa := PhysicsServer3D.body_get_direct_state(_body_a.get_rid())
		if sa:
			var inv_ia := (sa.inverse_inertia_tensor * n).dot(n)
			if inv_ia > 1e-6: ia = 1.0 / inv_ia
	if is_instance_valid(_body_b) and not _body_b.freeze:
		var sb := PhysicsServer3D.body_get_direct_state(_body_b.get_rid())
		if sb:
			var inv_ib := (sb.inverse_inertia_tensor * n).dot(n)
			if inv_ib > 1e-6: ib = 1.0 / inv_ib
	if ia > 0.0 and ib > 0.0:
		return (ia * ib) / (ia + ib)
	return maxf(maxf(ia, ib), 1.0)


func _point_velocity(body: RigidBody3D, world_point: Vector3) -> Vector3:
	var st := PhysicsServer3D.body_get_direct_state(body.get_rid())
	if st:
		return st.get_velocity_at_local_position(world_point - body.global_position)
	return body.linear_velocity + body.angular_velocity.cross(world_point - body.global_position)


func _set_param(axis: int, param: Generic6DOFJoint3D.Param, value: float) -> void:
	match axis:
		0: set_param_x(param, value)
		1: set_param_y(param, value)
		_: set_param_z(param, value)


func _get_param(axis: int, param: Generic6DOFJoint3D.Param) -> float:
	match axis:
		0: return get_param_x(param)
		1: return get_param_y(param)
	return get_param_z(param)


func _set_flag(axis: int, flag: Generic6DOFJoint3D.Flag, value: bool) -> void:
	match axis:
		0: set_flag_x(flag, value)
		1: set_flag_y(flag, value)
		_: set_flag_z(flag, value)


func _get_flag(axis: int, flag: Generic6DOFJoint3D.Flag) -> bool:
	match axis:
		0: return get_flag_x(flag)
		1: return get_flag_y(flag)
	return get_flag_z(flag)

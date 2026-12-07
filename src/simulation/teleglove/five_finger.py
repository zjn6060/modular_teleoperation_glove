"""Five-finger TeleGlove actuator groups and follower control mapping."""

FINGER_CONTROLS = {
    'index': ('index_mcp_abduction', 'j2', 'j3', 'j5', 'j6', 'j7'),
    'middle': ('middle_mcp_abduction', 'j10', 'j12', 'j13', 'j14', 'j15'),
    'little': ('little_mcp_abduction', 'j18', 'j20', 'j21', 'j22', 'j24'),
    'ring': ('ring_mcp_abduction', 'j26', 'j28', 'j29', 'j30', 'j31'),
    'thumb': ('thumb_mcp_abduction', 'thumb_A', 'thumb_C', 'thumb_D', 'thumb_E', 'thumb_F', 'thumb_H'),
}


def control_groups(names):
    """Resolve each finger's abduction control and linkage followers by name."""
    indices = {name: i for i, name in enumerate(names)}
    expected = {name for controls in FINGER_CONTROLS.values() for name in controls}
    if set(indices) != expected or len(indices) != len(names):
        raise ValueError('Actuator names do not match FINGER_CONTROLS.')
    lateral = {indices[controls[0]] for controls in FINGER_CONTROLS.values()}
    lateral.add(indices['thumb_H'])
    groups = {indices[name]: finger for finger, controls in FINGER_CONTROLS.items()
              for name in controls}
    defaults = {finger: indices[controls[1]]
                for finger, controls in FINGER_CONTROLS.items()}
    return lateral, groups, defaults

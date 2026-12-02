use serde_json::Value;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Hand {
    Left,
    Right,
}

impl Hand {
    pub fn parse(value: &str) -> Option<Self> {
        match value {
            "left" => Some(Self::Left),
            "right" => Some(Self::Right),
            _ => None,
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Self::Left => "left",
            Self::Right => "right",
        }
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct ControllerFrame {
    pub pose: Option<[f64; 7]>,
    pub trigger: Option<f64>,
    pub grip: Option<f64>,
    pub joystick_x: Option<f64>,
    pub joystick_y: Option<f64>,
    pub menu: Option<bool>,
    pub axis_click: Option<bool>,
    pub primary: Option<bool>,
    pub secondary: Option<bool>,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct XrFrame {
    pub sdk_timestamp_ns: Option<i64>,
    pub left: ControllerFrame,
    pub right: ControllerFrame,
}

impl XrFrame {
    pub fn controller(self, hand: Hand) -> ControllerFrame {
        match hand {
            Hand::Left => self.left,
            Hand::Right => self.right,
        }
    }
}

pub fn parse_frame(raw: &str) -> Result<XrFrame, String> {
    let outer: Value = serde_json::from_str(raw).map_err(|error| error.to_string())?;
    let value = match outer.get("value") {
        Some(Value::String(inner)) => {
            serde_json::from_str::<Value>(inner).map_err(|error| error.to_string())?
        }
        Some(inner @ Value::Object(_)) => inner.clone(),
        _ => return Err("missing JSON field: value".into()),
    };
    Ok(XrFrame {
        sdk_timestamp_ns: value.get("timeStampNs").and_then(Value::as_i64),
        left: parse_controller(&value, "left"),
        right: parse_controller(&value, "right"),
    })
}

fn parse_controller(root: &Value, hand: &str) -> ControllerFrame {
    let Some(controller) = root.get("Controller").and_then(|value| value.get(hand)) else {
        return ControllerFrame::default();
    };
    ControllerFrame {
        pose: controller
            .get("pose")
            .and_then(Value::as_str)
            .and_then(parse_pose),
        trigger: finite_number(controller.get("trigger")),
        grip: finite_number(controller.get("grip")),
        joystick_x: finite_number(
            controller
                .get("axisX")
                .or_else(|| controller.get("joystickX")),
        ),
        joystick_y: finite_number(
            controller
                .get("axisY")
                .or_else(|| controller.get("joystickY")),
        ),
        menu: controller.get("menuButton").and_then(Value::as_bool),
        axis_click: controller.get("axisClick").and_then(Value::as_bool),
        primary: controller.get("primaryButton").and_then(Value::as_bool),
        secondary: controller.get("secondaryButton").and_then(Value::as_bool),
    }
}

fn finite_number(value: Option<&Value>) -> Option<f64> {
    value
        .and_then(Value::as_f64)
        .filter(|value| value.is_finite())
}

fn parse_pose(value: &str) -> Option<[f64; 7]> {
    let values = value
        .split(',')
        .map(str::trim)
        .map(str::parse::<f64>)
        .collect::<Result<Vec<_>, _>>()
        .ok()?;
    let pose: [f64; 7] = values.try_into().ok()?;
    pose.iter().all(|value| value.is_finite()).then_some(pose)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_atomic_controller_input_fields_for_both_hands() {
        let inner = serde_json::json!({
            "timeStampNs": 123_i64,
            "Controller": {
                "left": {
                    "pose": "1,2,3,0,0,0,1",
                    "menuButton": true,
                    "axisClick": true,
                    "primaryButton": true,
                    "secondaryButton": false,
                    "axisX": -0.2,
                    "axisY": 0.4,
                    "trigger": 0.5,
                    "grip": 0.8
                },
                "right": {
                    "pose": "4,5,6,0,0,0,1",
                    "primaryButton": false,
                    "secondaryButton": true,
                    "trigger": 0.1,
                    "grip": 0.2
                }
            }
        });
        let outer = serde_json::json!({"value": inner.to_string()});
        let frame = parse_frame(&outer.to_string()).unwrap();
        assert_eq!(frame.sdk_timestamp_ns, Some(123));
        assert_eq!(frame.left.menu, Some(true));
        assert_eq!(frame.left.axis_click, Some(true));
        assert_eq!(frame.left.joystick_x, Some(-0.2));
        assert_eq!(frame.right.secondary, Some(true));
    }

    #[test]
    fn malformed_pose_does_not_discard_controller_controls() {
        let raw = r#"{"value":{"timeStampNs":1,"Controller":{"right":{"pose":"NaN,0,0,0,0,0,1","trigger":0.8,"grip":0.9}}}}"#;
        let frame = parse_frame(raw).unwrap();
        assert_eq!(frame.right.pose, None);
        assert_eq!(frame.right.trigger, Some(0.8));
        assert_eq!(frame.right.grip, Some(0.9));
    }
}

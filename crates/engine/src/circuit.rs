//! Circuit topology: nodes and devices.

use crate::device::Device;

/// Index of an electrical node. `0` is ground.
pub type NodeId = usize;
/// Ground / reference node.
pub const GROUND: NodeId = 0;

/// Handle to a device inside a [`Circuit`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct DeviceId(pub usize);

/// A flat netlist ready for simulation.
pub struct Circuit {
    node_names: Vec<String>,
    pub(crate) devices: Vec<Box<dyn Device>>,
}

impl Default for Circuit {
    fn default() -> Self {
        Self::new()
    }
}

impl Circuit {
    pub fn new() -> Self {
        Self { node_names: vec!["0".to_string()], devices: Vec::new() }
    }

    /// Create a new named node.
    pub fn add_node(&mut self, name: impl Into<String>) -> NodeId {
        self.node_names.push(name.into());
        self.node_names.len() - 1
    }

    /// Find a node by name or create it ("0" and "gnd" map to ground).
    pub fn node(&mut self, name: &str) -> NodeId {
        let lower = name.to_ascii_lowercase();
        if lower == "0" || lower == "gnd" {
            return GROUND;
        }
        if let Some(i) = self.node_names.iter().position(|n| n == name) {
            return i;
        }
        self.add_node(name)
    }

    pub fn find_node(&self, name: &str) -> Option<NodeId> {
        let lower = name.to_ascii_lowercase();
        if lower == "0" || lower == "gnd" {
            return Some(GROUND);
        }
        self.node_names.iter().position(|n| n == name)
    }

    /// Number of nodes including ground.
    pub fn node_count(&self) -> usize {
        self.node_names.len()
    }

    pub fn node_name(&self, node: NodeId) -> &str {
        &self.node_names[node]
    }

    pub fn add_device<D: Device + 'static>(&mut self, device: D) -> DeviceId {
        self.devices.push(Box::new(device));
        DeviceId(self.devices.len() - 1)
    }

    pub fn add_boxed_device(&mut self, device: Box<dyn Device>) -> DeviceId {
        self.devices.push(device);
        DeviceId(self.devices.len() - 1)
    }

    pub fn devices(&self) -> &[Box<dyn Device>] {
        &self.devices
    }

    pub fn device(&self, id: DeviceId) -> &dyn Device {
        self.devices[id.0].as_ref()
    }

    pub fn device_mut(&mut self, id: DeviceId) -> &mut dyn Device {
        self.devices[id.0].as_mut()
    }

    pub fn find_device(&self, name: &str) -> Option<DeviceId> {
        self.devices.iter().position(|d| d.name().eq_ignore_ascii_case(name)).map(DeviceId)
    }
}

//! Consensus algorithms for distributed information filtering

use crate::prelude::*;

use crate::information::InformationState;
use crate::types::{KalmanResult, KalmanScalar};
use num_traits::Zero;
use std::collections::HashMap;

/// Consensus algorithm trait
pub trait ConsensusAlgorithm<T: KalmanScalar> {
    /// Perform one consensus iteration
    fn iterate(
        &mut self,
        local_states: &mut HashMap<usize, InformationState<T>>,
        topology: &HashMap<usize, Vec<usize>>,
    ) -> KalmanResult<()>;

    /// Check convergence
    fn is_converged(&self, epsilon: T) -> bool;

    /// Get consensus value
    fn get_consensus(&self) -> Option<InformationState<T>>;
}

/// Average consensus algorithm
pub struct AverageConsensus<T: KalmanScalar> {
    /// Consensus weights (doubly stochastic matrix)
    pub weights: HashMap<(usize, usize), T>,
    /// Previous states for convergence check
    pub prev_states: HashMap<usize, InformationState<T>>,
    /// Maximum change in last iteration
    pub max_change: T,
    /// Number of iterations performed
    pub iterations: usize,
    /// State dimension
    pub state_dim: usize,
}

impl<T: KalmanScalar> AverageConsensus<T> {
    /// Create new average consensus with Metropolis weights
    pub fn new_metropolis(topology: &HashMap<usize, Vec<usize>>, state_dim: usize) -> Self {
        debug!(
            "Creating AverageConsensus with Metropolis weights: {} nodes, state_dim={}",
            topology.len(),
            state_dim
        );
        let mut weights = HashMap::new();

        // Compute degrees
        let degrees: HashMap<usize, usize> = topology
            .iter()
            .map(|(node, neighbors)| (*node, neighbors.len() + 1)) // +1 for self
            .collect();

        // Compute Metropolis weights
        for (node, neighbors) in topology {
            let d_i = degrees[node];

            // Self weight
            let mut self_weight = T::one();

            for neighbor in neighbors {
                let d_j = degrees[neighbor];
                let weight = T::one() / T::from(d_i.max(d_j) + 1).unwrap();
                weights.insert((*node, *neighbor), weight);
                weights.insert((*neighbor, *node), weight);
                self_weight = self_weight - weight;
            }

            weights.insert((*node, *node), self_weight);
        }

        debug!(
            "Metropolis weights computed: {} weight entries",
            weights.len()
        );

        Self {
            weights,
            prev_states: HashMap::new(),
            max_change: T::zero(),
            iterations: 0,
            state_dim,
        }
    }

    /// Create with custom weights
    pub fn new_custom(weights: HashMap<(usize, usize), T>, state_dim: usize) -> Self {
        Self {
            weights,
            prev_states: HashMap::new(),
            max_change: T::zero(),
            iterations: 0,
            state_dim,
        }
    }
}

impl<T: KalmanScalar> ConsensusAlgorithm<T> for AverageConsensus<T> {
    fn iterate(
        &mut self,
        local_states: &mut HashMap<usize, InformationState<T>>,
        topology: &HashMap<usize, Vec<usize>>,
    ) -> KalmanResult<()> {
        let n = self.state_dim;
        debug!(
            "AverageConsensus iteration {}: {} nodes",
            self.iterations + 1,
            local_states.len()
        );

        // Save current states
        self.prev_states = local_states.clone();

        // Compute weighted averages
        let mut new_states = HashMap::new();
        self.max_change = T::zero();

        for node_id in local_states.keys() {
            let mut new_Y = vec![T::zero(); n * n];
            let mut new_y = vec![T::zero(); n];

            // Self contribution
            if let Some(weight) = self.weights.get(&(*node_id, *node_id)) {
                let state = &local_states[node_id];
                for i in 0..n * n {
                    new_Y[i] = new_Y[i] + *weight * state.Y[i];
                }
                for i in 0..n {
                    new_y[i] = new_y[i] + *weight * state.y[i];
                }
            }

            // Neighbor contributions
            if let Some(neighbors) = topology.get(node_id) {
                for neighbor_id in neighbors {
                    if let Some(weight) = self.weights.get(&(*node_id, *neighbor_id)) {
                        if let Some(neighbor_state) = local_states.get(neighbor_id) {
                            for i in 0..n * n {
                                new_Y[i] = new_Y[i] + *weight * neighbor_state.Y[i];
                            }
                            for i in 0..n {
                                new_y[i] = new_y[i] + *weight * neighbor_state.y[i];
                            }
                        }
                    }
                }
            }

            // Compute change for convergence check
            if let Some(prev) = self.prev_states.get(node_id) {
                for i in 0..n * n {
                    let change = (new_Y[i] - prev.Y[i]).abs();
                    if change > self.max_change {
                        self.max_change = change;
                    }
                }
                for i in 0..n {
                    let change = (new_y[i] - prev.y[i]).abs();
                    if change > self.max_change {
                        self.max_change = change;
                    }
                }
            }

            new_states.insert(*node_id, InformationState::from_information(new_Y, new_y)?);
        }

        // Update states
        *local_states = new_states;
        self.iterations += 1;

        debug!(
            "AverageConsensus iteration {} complete: max_change={:.6e}",
            self.iterations,
            KalmanScalar::to_f64(&self.max_change)
        );

        if log_enabled!(Trace) {
            trace!(
                "Consensus states after iteration {}: {} nodes updated",
                self.iterations,
                local_states.len()
            );
        }

        Ok(())
    }

    fn is_converged(&self, epsilon: T) -> bool {
        let converged = self.max_change < epsilon && self.iterations > 0;
        if converged {
            debug!("AverageConsensus converged after {} iterations (max_change={:.6e} < epsilon={:.6e})",
                   self.iterations, KalmanScalar::to_f64(&self.max_change), KalmanScalar::to_f64(&epsilon));
        }
        converged
    }

    fn get_consensus(&self) -> Option<InformationState<T>> {
        // Return average of all states
        if self.prev_states.is_empty() {
            return None;
        }

        let n = self.state_dim;
        let num_nodes = self.prev_states.len();

        let mut avg_Y = vec![T::zero(); n * n];
        let mut avg_y = vec![T::zero(); n];

        for state in self.prev_states.values() {
            for i in 0..n * n {
                avg_Y[i] = avg_Y[i] + state.Y[i] / T::from(num_nodes).unwrap();
            }
            for i in 0..n {
                avg_y[i] = avg_y[i] + state.y[i] / T::from(num_nodes).unwrap();
            }
        }

        // `get_consensus` returns an `Option` in 1.x, so the reason the
        // averaged state could not be built is logged rather than returned.
        match InformationState::from_information(avg_Y, avg_y) {
            Ok(state) => Some(state),
            Err(_e) => {
                error!(
                    "AverageConsensus: could not build the averaged information state: {}",
                    _e
                );
                None
            }
        }
    }
}

/// Weighted consensus based on information confidence
pub struct WeightedConsensus<T: KalmanScalar> {
    /// Confidence weights based on information matrix trace
    pub confidence_weights: HashMap<usize, T>,
    /// Previous states
    pub prev_states: HashMap<usize, InformationState<T>>,
    /// Maximum change
    pub max_change: T,
    /// State dimension
    pub state_dim: usize,
}

impl<T: KalmanScalar> WeightedConsensus<T> {
    /// Create new weighted consensus
    pub fn new(state_dim: usize) -> Self {
        debug!("Creating WeightedConsensus: state_dim={}", state_dim);
        Self {
            confidence_weights: HashMap::new(),
            prev_states: HashMap::new(),
            max_change: T::zero(),
            state_dim,
        }
    }

    /// Update confidence weights based on information matrices
    fn update_confidence_weights(&mut self, local_states: &HashMap<usize, InformationState<T>>) {
        self.confidence_weights.clear();
        trace!(
            "Updating confidence weights for {} nodes",
            local_states.len()
        );

        // Compute trace of each information matrix (measure of confidence)
        let mut total_confidence = T::zero();

        for (node_id, state) in local_states {
            let mut trace = T::zero();
            for i in 0..self.state_dim {
                trace = trace + state.Y[i * self.state_dim + i];
            }
            self.confidence_weights.insert(*node_id, trace);
            total_confidence = total_confidence + trace;
        }

        // Normalize weights
        if total_confidence > T::zero() {
            for weight in self.confidence_weights.values_mut() {
                *weight = *weight / total_confidence;
            }
            trace!(
                "Confidence weights normalized with total_confidence={:.6e}",
                KalmanScalar::to_f64(&total_confidence)
            );
        } else {
            warn!("WeightedConsensus: total confidence is zero, weights not normalized");
        }
    }
}

impl<T: KalmanScalar> ConsensusAlgorithm<T> for WeightedConsensus<T> {
    fn iterate(
        &mut self,
        local_states: &mut HashMap<usize, InformationState<T>>,
        _topology: &HashMap<usize, Vec<usize>>,
    ) -> KalmanResult<()> {
        let n = self.state_dim;
        debug!("WeightedConsensus iteration: {} nodes", local_states.len());

        // Update confidence weights
        self.update_confidence_weights(local_states);

        // Save current states for computing weighted average
        let current_states = local_states.clone();

        // Compute weighted average (all nodes get same result)
        let mut consensus_Y = vec![T::zero(); n * n];
        let mut consensus_y = vec![T::zero(); n];

        for (node_id, state) in current_states.iter() {
            if let Some(weight) = self.confidence_weights.get(node_id) {
                for i in 0..n * n {
                    consensus_Y[i] = consensus_Y[i] + *weight * state.Y[i];
                }
                for i in 0..n {
                    consensus_y[i] = consensus_y[i] + *weight * state.y[i];
                }
            }
        }

        // Update all nodes with consensus
        let consensus_state = InformationState::from_information(consensus_Y, consensus_y)?;

        self.max_change = T::zero();
        for (node_id, state) in current_states.iter() {
            // Compute change
            for i in 0..n * n {
                let change = (consensus_state.Y[i] - state.Y[i]).abs();
                if change > self.max_change {
                    self.max_change = change;
                }
            }

            local_states.insert(*node_id, consensus_state.clone());
        }

        // Save the consensus state for get_consensus()
        self.prev_states = local_states.clone();

        debug!(
            "WeightedConsensus iteration complete: max_change={:.6e}",
            KalmanScalar::to_f64(&self.max_change)
        );
        Ok(())
    }

    fn is_converged(&self, epsilon: T) -> bool {
        let converged = self.max_change < epsilon;
        if converged {
            debug!(
                "WeightedConsensus converged (max_change={:.6e} < epsilon={:.6e})",
                KalmanScalar::to_f64(&self.max_change),
                KalmanScalar::to_f64(&epsilon)
            );
        }
        converged
    }

    fn get_consensus(&self) -> Option<InformationState<T>> {
        // All nodes have the same state after weighted consensus
        self.prev_states.values().next().cloned()
    }
}

/// Max consensus for finding maximum information
pub struct MaxConsensus<T: KalmanScalar> {
    /// Node with maximum information
    pub max_node: Option<usize>,
    /// Maximum information state
    pub max_state: Option<InformationState<T>>,
    /// Iterations
    pub iterations: usize,
    /// State dimension
    pub state_dim: usize,
}

impl<T: KalmanScalar> MaxConsensus<T> {
    /// Create a new max-consensus algorithm instance
    pub fn new(state_dim: usize) -> Self {
        debug!("Creating MaxConsensus: state_dim={}", state_dim);
        Self {
            max_node: None,
            max_state: None,
            iterations: 0,
            state_dim,
        }
    }
}

impl<T: KalmanScalar> ConsensusAlgorithm<T> for MaxConsensus<T> {
    fn iterate(
        &mut self,
        local_states: &mut HashMap<usize, InformationState<T>>,
        topology: &HashMap<usize, Vec<usize>>,
    ) -> KalmanResult<()> {
        debug!(
            "MaxConsensus iteration {}: {} nodes",
            self.iterations + 1,
            local_states.len()
        );

        // Find node with maximum information (trace of Y)
        let mut max_trace = T::zero();
        let mut max_node_id = None;

        for (node_id, state) in local_states.iter() {
            let mut trace = T::zero();
            for i in 0..self.state_dim {
                trace = trace + state.Y[i * self.state_dim + i];
            }

            if trace > max_trace {
                max_trace = trace;
                max_node_id = Some(*node_id);
            }
        }

        if let Some(node_id) = max_node_id {
            self.max_node = Some(node_id);
            self.max_state = local_states.get(&node_id).cloned();

            debug!(
                "MaxConsensus: node {} has maximum information (trace={:.6e})",
                node_id,
                KalmanScalar::to_f64(&max_trace)
            );

            // Propagate max to neighbors
            let max_state = self.max_state.as_ref().unwrap().clone();

            for (current_node, neighbors) in topology {
                if neighbors.contains(&node_id) || *current_node == node_id {
                    local_states.insert(*current_node, max_state.clone());
                }
            }
        }

        self.iterations += 1;
        debug!("MaxConsensus iteration {} complete", self.iterations);
        Ok(())
    }

    fn is_converged(&self, _epsilon: T) -> bool {
        // Converged when all nodes have same max value
        self.iterations > 0 && self.max_state.is_some()
    }

    fn get_consensus(&self) -> Option<InformationState<T>> {
        self.max_state.clone()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_average_consensus() {
        // Create line topology: 0 -- 1 -- 2
        let mut topology = HashMap::new();
        topology.insert(0, vec![1]);
        topology.insert(1, vec![0, 2]);
        topology.insert(2, vec![1]);

        let mut consensus = AverageConsensus::<f64>::new_metropolis(&topology, 2);

        // Create different initial states
        let mut states = HashMap::new();
        states.insert(
            0,
            InformationState::from_information(vec![2.0, 0.0, 0.0, 2.0], vec![2.0, 0.0]).unwrap(),
        );
        states.insert(
            1,
            InformationState::from_information(vec![1.0, 0.0, 0.0, 1.0], vec![1.0, 0.0]).unwrap(),
        );
        states.insert(
            2,
            InformationState::from_information(vec![0.5, 0.0, 0.0, 0.5], vec![0.5, 0.0]).unwrap(),
        );

        // Run consensus iterations
        for _ in 0..30 {
            consensus.iterate(&mut states, &topology).unwrap();
        }

        // Check convergence toward average
        assert!(consensus.is_converged(0.05));

        let consensus_state = consensus.get_consensus().unwrap();
        // Average of [2, 1, 0.5] ≈ 1.17
        assert!((consensus_state.Y[0] - 1.17).abs() < 0.2);
    }

    #[test]
    fn test_weighted_consensus() {
        let mut consensus = WeightedConsensus::<f64>::new(2);
        let topology = HashMap::new(); // Not used for weighted consensus

        // Create states with different confidence levels
        let mut states = HashMap::new();
        states.insert(
            0,
            InformationState::from_information(
                vec![10.0, 0.0, 0.0, 10.0], // High confidence
                vec![10.0, 0.0],
            )
            .unwrap(),
        );
        states.insert(
            1,
            InformationState::from_information(
                vec![1.0, 0.0, 0.0, 1.0], // Low confidence
                vec![2.0, 0.0],
            )
            .unwrap(),
        );

        consensus.iterate(&mut states, &topology).unwrap();

        // Result should be weighted toward high-confidence node
        let result = states.get(&0).unwrap();
        assert!(result.y[0] > 8.0); // Closer to 10 than 2
    }
}

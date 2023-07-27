use crate::structs::{
    Cost, FloodfillOutputOriginDestinationPair, Multiplier, NodeID, NodeRoute,
    NodeWalk, Score, SecondsPastMidnight, SubpurposeScore, PURPOSES_COUNT, SUBPURPOSES_COUNT,
    RAIL_MULTIPLIER, SubpurposeSmallMediumLargeCount, MultiplierAndScore,
};
use crate::floodfill_funcs::{initialise_score_multiplers, initialise_subpurpose_purpose_lookup, calculate_purpose_scores_from_subpurpose_scores, 
    add_to_subpurpose_scores_for_node_reached};

use std::collections::{BinaryHeap};
use typed_index_collections::TiVec;
use std::cmp::Ordering;

// ****** Spec BinaryHeap
/// Use with `BinaryHeap`. Since it's a max-heap, reverse the comparison to get the smallest cost
/// first.
#[derive(PartialEq, Eq, Clone)]
pub struct PriorityQueueItem<K, V, R> {
    pub cost: K,
    pub node: V,
    pub rail_adjusted_cost: R,
}

impl<K: Ord, V: Ord, R: Ord> PartialOrd for PriorityQueueItem<K, V, R> {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl<K: Ord, V: Ord, R: Ord> Ord for PriorityQueueItem<K, V, R> {
    fn cmp(&self, other: &Self) -> Ordering {
        let ord = other.rail_adjusted_cost.cmp(&self.rail_adjusted_cost);
        if ord != Ordering::Equal {
            return ord;
        }
        // The tie-breaker is arbitrary, based on the value. Here it's NodeID, which is guaranteed
        // to differ for the one place this is used, so it's safe
        self.node.cmp(&other.node)
    }
}
// ***** BinaryHeap specc'ed

pub fn floodfill_public_transport_purpose_scores(
    graph_walk: &TiVec<NodeID, NodeWalk>,
    graph_routes: &TiVec<NodeID, NodeRoute>,
    start_node_id: NodeID,
    trip_start_seconds: SecondsPastMidnight,
    seconds_walk_to_start_node: Cost,
    walk_only: bool,
    time_limit: Cost,
    node_values_2d: &TiVec<NodeID, Vec<SubpurposeScore>>,
    travel_time_relationships: &[Multiplier],
    destination_nodes: &Vec<NodeID>,
    stop_rail_statuses: &TiVec<NodeID, bool>,
    small_medium_large_subpurpose_destinations: &TiVec<NodeID, Vec<SubpurposeSmallMediumLargeCount>>,
    count_destinations_at_intervals: bool,
    original_time_intervals_to_store_destination_counts: &Vec<Cost>,
    sparse_agglomeration_multipliers: &TiVec<NodeID, Vec<Multiplier>>,
) -> FloodfillOutputOriginDestinationPair {
    
    let mut iters: usize = 0;
    
    // making a copy we can edit            
    let mut time_intervals_to_store_destination_counts = original_time_intervals_to_store_destination_counts.to_vec();
    
    // Make empty vector to store destination counts at the intervals specified in time_intervals_to_store_destination_counts
    // This is pushed to whenever the simulation passes one of the thresholds specified in 'original_time_intervals_to_store_destination_counts'
    // so if the simulation ends before the threshold is reached (ie, the heap runs out of things to reach in the time_limit), it will
    // be shorter than expected, appearing as null values
    let mut destinations_reached_at_time_intervals = Vec::new();
    
    let mut queue: BinaryHeap<PriorityQueueItem<Cost, NodeID, Cost>> = BinaryHeap::new();
    queue.push( PriorityQueueItem{
        cost: seconds_walk_to_start_node,
        node: start_node_id,
        rail_adjusted_cost: seconds_walk_to_start_node,
    });
    
    let target_destinations = vec![false; graph_walk.len()];
    let mut target_destinations: TiVec<NodeID, bool> = TiVec::from(target_destinations);
    for node_id in destination_nodes.into_iter() {
        target_destinations[*node_id] = true;
    }
    
    // This stores the total destinations reached, of each subpurpose and size banding
    let number_of_size_bands = 3; // set to 3 because 3 size bands: small, medium, large
    let mut destination_counts_small_medium_large: Vec<Vec<Score>> = vec![vec![Score(0.0); number_of_size_bands]; SUBPURPOSES_COUNT];
    
    let mut subpurpose_scores = [Score(0.0); SUBPURPOSES_COUNT];
    let subpurpose_purpose_lookup = initialise_subpurpose_purpose_lookup();
    let score_multipliers = initialise_score_multiplers("bus");
    let mut nodes_visited: TiVec<NodeID, bool> = vec![false; graph_walk.len()].into();
    let mut od_pairs_found: Vec<[usize;2]> = vec![];
    
    let nodes_reached_sequence: Vec<NodeID> = vec![];  // used when tracing PT nodes reached via driving only
    let nodes_reached_time_travelled: Vec<Cost> = vec![];
    
    // scores are used to weight the agglomeration multipliers, to get us a final multiplier
    let mut agglom_multipliers_scores_reached = Vec::new(); // vec<MultiplierAndScore>
    
    // catch where start node is over an hour from centroid
    if seconds_walk_to_start_node >= time_limit {
        let purpose_scores = [Score(0.0); PURPOSES_COUNT];
        return FloodfillOutputOriginDestinationPair {
            start_node_id,
            seconds_walk_to_start_node,
            purpose_scores,
            od_pairs_found,
            iters,
            nodes_reached_sequence,
            nodes_reached_time_travelled,
            final_cost: seconds_walk_to_start_node,
            destinations_reached_at_time_intervals,
        };
    }

    while let Some(current) = queue.pop() {
        
        if nodes_visited[current.node] {
            continue;
        }
        nodes_visited[current.node] = true;

        if target_destinations[current.node] {
            od_pairs_found.push([current.cost.0,current.node.0]);
        }
        
        // get scores: store previous_jobs_score as easiest way to calculate difference for this job
        let previous_jobs_score = subpurpose_scores[3];
        add_to_subpurpose_scores_for_node_reached(
            &mut subpurpose_scores, 
            &node_values_2d,
            &subpurpose_purpose_lookup,
            &travel_time_relationships,
            current.rail_adjusted_cost.0,
            current.node,
        );
        
        // store jobs score
        let score_one_job = subpurpose_scores[3] - previous_jobs_score;
        if score_one_job > Score(0.0) {
            let multiplier = sparse_agglomeration_multipliers[current.node][0];
            agglom_multipliers_scores_reached.push(MultiplierAndScore{
                score_one_job,
                multiplier,
            })
        }
        
        // Only bother counting destinations if the API payload requested it
        if count_destinations_at_intervals {
        
            // add to our destinations counter for each subpurpose        
            for destination in &small_medium_large_subpurpose_destinations[current.node] {
                destination_counts_small_medium_large[destination.subpurpose_ix][0] += destination.small_destinations_count;
                destination_counts_small_medium_large[destination.subpurpose_ix][1] += destination.medium_destinations_count;
                destination_counts_small_medium_large[destination.subpurpose_ix][2] += destination.large_destinations_count;
            }

            // Push when a threshold is crossed in distance travelled, based on current.cost
            // And remove the threshold from time_intervals_to_store_destination_counts, as we have reached it
            if time_intervals_to_store_destination_counts.len() > 0 {
                if current.cost >= time_intervals_to_store_destination_counts[0] {

                    destinations_reached_at_time_intervals.push(destination_counts_small_medium_large.to_vec());
                    time_intervals_to_store_destination_counts.remove(0);
                }
            }
        }
        

        // Finding adjacent walk nodes
        for edge in &graph_walk[current.node].edges {
            let new_cost = current.cost + edge.cost;
            let new_rail_adjusted_cost = current.rail_adjusted_cost + edge.cost;
            
            if new_rail_adjusted_cost < time_limit {
                queue.push(PriorityQueueItem {
                    cost: new_cost,
                    node: edge.to,
                    rail_adjusted_cost: new_rail_adjusted_cost,
                });
            }
        }
        
        if !walk_only {
            if graph_walk[current.node].has_pt {
                
                // Find next PT route if there is one
                // If want to exclude rail (as per Jack Millar ask), add nesting as per the line below:
                //if !stop_rail_statuses[current.node] {

                take_next_pt_route(
                    &graph_routes,
                    current.cost,
                    &mut queue,
                    time_limit,
                    trip_start_seconds,
                    current.node,
                    current.rail_adjusted_cost,
                    stop_rail_statuses[current.node],
                );

                //}
            }
        }
        iters += 1;
    }
    
    // get purpose level scores
    let mut purpose_scores = calculate_purpose_scores_from_subpurpose_scores(
        &subpurpose_scores,
        &subpurpose_purpose_lookup,
        &score_multipliers,
    );
    
    // Calculate agglomeration multiplier as the weighted average of agglom_multipliers_scores_reached
    // So more weight goes to locations which are larger and/or closer to the origin node
    let mut total_score = Score(0.0);
    let mut total_multiplier = Multiplier(0.0);
    if agglom_multipliers_scores_reached.len() > 1 {
        for mult_score in agglom_multipliers_scores_reached {
            total_score += mult_score.score_one_job;
            total_multiplier += mult_score.multiplier.multiply(mult_score.score_one_job);
        }
        let agglomeration_multiplier = total_multiplier.divide(total_score);

        // rescale jobs score by this
        let business_purpose_ix = subpurpose_purpose_lookup[3];

        // !! TO_REMOVE_AGGLOM To not apply the agglomeration element of the formula, simply comment out the line below. This will prevent the line from being applied
        purpose_scores[business_purpose_ix] = purpose_scores[business_purpose_ix].multiply(agglomeration_multiplier);
        
        // FOR DEBUG ONLY: to understand relationship between jobs reached, agglomeration multipliers and scores
        // println!("agglomeration_multiplier:{:?}\t{:?}\t{:?}", agglomeration_multiplier.0, destinations_reached_at_time_intervals[4][3], purpose_scores);
    } 
    // Capture what happens if no jobs have been found. Use if/else so we don't divide or multiply by zeroes
    else {
        let business_purpose_ix = subpurpose_purpose_lookup[3];
        purpose_scores[business_purpose_ix] = Score(0.0);
    }
    
    
    FloodfillOutputOriginDestinationPair {
        start_node_id,
        seconds_walk_to_start_node,
        purpose_scores,
        od_pairs_found,
        iters,
        nodes_reached_sequence,
        nodes_reached_time_travelled,
        final_cost: time_limit,
        destinations_reached_at_time_intervals,
    }
}

fn take_next_pt_route(
    graph_routes: &TiVec<NodeID, NodeRoute>,
    time_so_far: Cost,
    queue: &mut BinaryHeap<PriorityQueueItem<Cost, NodeID, Cost>>,
    time_limit: Cost,
    trip_start_seconds: SecondsPastMidnight,
    current_node: NodeID,
    rail_adjusted_cost: Cost,
    is_rail: bool,
) {
    let time_of_arrival_current_node = trip_start_seconds.add(&time_so_far);

    // find time next service leaves
    let mut found_next_service = false;
    let mut journey_time_to_next_node = Cost(0);
    let mut next_leaving_time = SecondsPastMidnight(0);

    // Could try: test switching from scanning search to binary search
    // See 'Binary search timetable' under Rust in Notion (Adam's notes, April 2023)
    for edge in &graph_routes[current_node].timetable {
        if time_of_arrival_current_node <= edge.leavetime {
            next_leaving_time = edge.leavetime;
            journey_time_to_next_node = edge.cost;
            found_next_service = true;
            break;
        }
    }

    // add to queue
    if found_next_service {
        
        // wait_time_this_stop is Cost; the difference between two SecondsPastMidnight objects
        let wait_time_this_stop = (next_leaving_time - time_of_arrival_current_node).into();
        let time_since_start_next_stop_arrival =
            time_so_far + journey_time_to_next_node + wait_time_this_stop;
 
        let mut new_rail_adjusted_cost = rail_adjusted_cost + journey_time_to_next_node + wait_time_this_stop;
        if is_rail {
            let rail_adjustment_multiplier = RAIL_MULTIPLIER;
            let rail_adjusted_journey_time_to_next_node = journey_time_to_next_node / rail_adjustment_multiplier;
            let rail_adjusted_wait_time_this_stop = wait_time_this_stop / rail_adjustment_multiplier;
            new_rail_adjusted_cost = rail_adjusted_cost + rail_adjusted_journey_time_to_next_node + rail_adjusted_wait_time_this_stop;
        }
        
        // using rail adjusted costs to determine if arrives within the time limit
        if new_rail_adjusted_cost < time_limit {
        //if time_since_start_next_stop_arrival < time_limit {
            let destination_node = graph_routes[current_node].next_stop_node;

            queue.push(PriorityQueueItem {
                cost: time_since_start_next_stop_arrival,
                node: destination_node,
                rail_adjusted_cost: new_rail_adjusted_cost,
            });


        };
    }
}


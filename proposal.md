Vehicle-to-Vehicle (V2V) Collision Avoidance System
Course Name: CS-335: Internet of Things
BESE-14A
Name Reg No
Tayyab bin Kashif 454166
Sabih Ali 464809
Nauman Chaudhry 454876
1. Project Idea
We propose a decentralized Internet of Vehicles (IoV) collision-avoidance system. Nearby vehicles share
their position, speed, heading and braking status through Vehicle-to-Vehicle (V2V) messages. Each car combines
received information with its own observations, predicts possible collisions and responds by warning or braking.
This is particularly useful when other cars are hidden by buildings or outside local sensor range; no central
controller is required.
2. Proposed Design and Implementation
We will use SUMO (Simulation of Urban MObility) for roads, intersections, vehicle motion and traffic,
controlled by Python through TraCI. The V2V communication layer will be modeled in Python using
configurable message range, update interval, delay and packet loss. Each vehicle will independently execute the
following loop:
1. Sense: Read its position, velocity and heading from SUMO; model limited sensor range and line-of-sight
obstructions to represent what the vehicle can detect locally.
2. Exchange: Broadcast a compact timestamped state packet to nearby simulated vehicles; deliver packets
after the configured delay or discard them according to packet-loss settings.
3. Predict: Estimate nearby vehicles’ short-term paths using motion states, and calculate time-to-collision
(TTC) or predicted minimum separation at crossing/conflict points.
4. Act: If collision risk exceeds a threshold, trigger a warning and/or command deceleration through TraCI.
Updated states are shared in the next cycle.
We will construct blind-intersection, sudden-braking and multi-vehicle traffic scenarios, varying vehicle
speed, density and visibility. Both V2V-enabled and local-sensing-only vehicles will run under the same initial
conditions.
3. Evaluation Parameters
The primary metric is collision rate: collisions divided by total simulated encounters/runs. We will additionally
record warning lead time (seconds before predicted impact when a hazard is first detected), braking response
time, and minimum inter-vehicle distance. To evaluate networking, we will vary packet delay, loss rate and
broadcast frequency, measuring when shared information becomes too stale to help. Repeated trials with matched
starting conditions will quantify the improvement of V2V over local sensing only, including any unnecessary
braking or false warnings.
4. Novelty and Comparison with Existing Approaches
Conventional autonomous-driving systems principally seek to improve the individual vehicle’s sensing, perception
and driving decisions. Yet even sophisticated onboard sensors cannot directly observe a vehicle hidden behind an
obstruction. Our project shifts the emphasis from the individual “thing” to the network of cooperating
things: vehicles exchange observations and intentions so they can anticipate hazards earlier and coordinate safer
responses. Since V2V and cooperative driving already exist, our contribution is not a new communication standard,
but a controlled, measurable demonstration of when network-assisted driving outperforms independently
sensing vehicles—and how communication imperfections limit that benefit.
1
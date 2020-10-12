# Parking

## Mission and Scope

### Motivation 
A desirable feature of Duckietown is the ability to park Duckiebots in a safe static state. The parking feature replicates the familiar scenario in real world driving when the driver no longer needs the transportation service offered by the vehicle. Parking allows the vehicle to be stored in a safe static state, without obstructing active Duckietown traffic, until the vehicle is summoned for further transportation services within Duckietown. Additionally, a parking feature allows for a variety of other benefits within Duckietown such as decreased traffic congestion on the roads as well as the potential for the recharging of the Duckiebot batteries while in a parked state.



## Realization
There was no previous working implementation of parking within Duckietown. In order to approach the problem, I first designed a physical parking slot to park the Duckiebots. 
The slot, as shown in the figure below, consits of a blue line, which the robot follows in order to park itself, a red stop line determines the end of the slot.

The parking mode starts during the “LANE_FOLLOWING” mode, after the recognition of the parking Apriltag. The robot then searches for the parking slot, entering the mode “LOOKING_FOR_PARKING”, and it goes on following the lane until it reaches a fixed distance from the blue line. Then it starts following the line, and the Controller gains as well as the linear velocity, are adjusted for a better maneuver. When the robot arrives at a fixed distance in front of the red line, it stops and the “PARKED” mode is started. After a fixed time (5s) the robot goes back to the lane, following the blue line with a negative velocity: this mode has been called “EXITING_FROM_PARKING”. When the robot estimates being in the lane, the “LANE_FOLLOWING” mode is restored. This happens when the robot processes a white line within a fixed distance on its right.  

In order to implement the parking, I've added to the configuration file of the package FSM the statuses relating to the parking maneuver and I've implemented the following FSM scheme. Also the events for the statuses transitions have been defined as shown.



### Line Detection

In order to make the robot to recognize blue lines I've made some changes to the line detector packages, adding the parameters for the blue color, which range is defined in HSV scale as: [92,88,83] – [135,255,255]. If for some reasons it will be necessary to modify them, you can always set new parameters in the config file of the package.


### Line Following

The package “slim_parking” has been initially realized  as a replacement package for the Lane Filter package. The reason is that the scope of this package was to generate an estimation of the position of the robot  respect to the center of the blue line, where the position is defined as the lateral and the angular error from the center of the line. This value will be used from the Controller node to generate the control signal,  so despite moving the position estimation from the center of the line to the center of the blue line the Controller will still bring this error to zero.
The main change to the code concerns the  interface of the lane filter node, where to generate the estimation of the robot position I added the following procedure, which calculates an estimation for each segment (it generates a vote for one segment). All estimates then will be processed as usual.

`     def generateVote(self, segment):
        p1 = np.array([segment.points[0].x, segment.points[0].y])
        p2 = np.array([segment.points[1].x, segment.points[1].y])
        t_hat = (p2 - p1) / np.linalg.norm(p2 - p1)

        n_hat = np.array([-t_hat[1], t_hat[0]])
        d1 = np.inner(n_hat, p1)
        d2 = np.inner(n_hat, p2)
        l1 = np.inner(t_hat, p1)
        l2 = np.inner(t_hat, p2)
        if (l1 < 0):
            l1 = -l1
        if (l2 < 0):
            l2 = -l2

        l_i = (l1 + l2) / 2
        d_i = (d1 + d2) / 2

        phi_i = np.arcsin(t_hat[1])
`

## How to test the code on the gym

## How to test the code on the real robot
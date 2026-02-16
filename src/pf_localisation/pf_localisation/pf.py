from geometry_msgs.msg import Pose, PoseArray, Quaternion, Point
from . pf_base import PFLocaliserBase
import random
import numpy as np
import math
from . util import rotateQuaternion, getHeading


class PFLocaliser(PFLocaliserBase):
       
    def __init__(self, logger, clock):
        # ----- Call the superclass constructor
        super().__init__(logger, clock)
        
        # ----- Set motion model parameters
        self.new_particle_freq = {}
        self.ODOM_ROTATION_NOISE = 0.03	# Odometry model rotation noise
        self.ODOM_TRANSLATION_NOISE = 0.03	# Odometry x axis (forward) noise
        self.ODOM_DRIFT_NOISE = 0.03	# Odometry y axis (side-side) noise
        self.likelihood_for_pose = []
        self.w_slow = 0.0
        self.w_fast = 0.0
 
        # ----- Sensor model parameters
        self.NUMBER_PREDICTED_READINGS = 20     # Number of readings to predict
        self.initialpose_check = Pose()
        
       
    def initialise_particle_cloud(self, initialpose):
        """
        Set particle cloud to initialpose plus noise

        Called whenever an initialpose message is received (to change the
        starting location of the robot), or a new occupancy_map is received.
        self.particlecloud can be initialised here. Initial pose of the robot
        is also set here.
        
        :Args:
            | initialpose: the initial pose estimate
        :Return:
            | (geometry_msgs.msg.PoseArray) poses of the particles
        """
        self.particlecloud = PoseArray()

        for i in range(1000):
            random_pose = Pose()
            random_pose.position.x = initialpose.pose.pose.position.x + random.gauss(0,0.5)
            random_pose.position.y = initialpose.pose.pose.position.y + random.gauss(0,0.5)
            random_pose.position.z = initialpose.pose.pose.position.z
            random_pose.orientation = rotateQuaternion(initialpose.pose.pose.orientation,random.gauss(0,0.3))
            self.particlecloud.poses.append(random_pose)
        return self.particlecloud

    
    # def update_particle_cloud(self, scan):
    #     """
    #     This should use the supplied laser scan to update the currentPoseWithCovariance
    #         | scan (sensor_msgs.msg.LaserScan): laser scan to use for update

    #      """
    #     # self

    #     likelihoods = []
    #     for x in self.particlecloud.poses:
    #         likelihoods.append(self.sensor_model.get_weight(scan,x))

    #     weights = np.array(likelihoods)
    #     if np.sum(weights) > 0:
    #         weights /= np.sum(weights)
    #     else:
    #         weights.fill(1.0/len(weights))

    #     cdf = [weights[0]]
    #     for i in range(1,len(weights)):
    #         cdf.append(cdf[i-1] + weights[i])

    #     M = 700                          # Number of particles to sample
    #     num_explore = 300                 # random guesses 5 percent 
    #     threshhold = random.uniform(0,1/M)

    #     k = 0                               # index of the particle being added 
    #     S = PoseArray()                        # final set with new weights   
    #     u = [threshhold]                    # threshhold array 
    #     for h in range(M):
    #         while(u[h] > cdf[k]):
    #             k +=1
    #         new_pose = Pose()
    #         new_pose.position.x = self.particlecloud.poses[k].position.x + random.gauss(0,0.05)
    #         new_pose.position.y = self.particlecloud.poses[k].position.y + random.gauss(0,0.05)
    #         new_pose.position.z = self.particlecloud.poses[k].position.z
    #         new_pose.orientation = rotateQuaternion(self.particlecloud.poses[k].orientation, random.gauss(0,0.05))
    #         S.poses.append(new_pose)
    #         u.append(u[h] + 1/M) 


    #     for j in range(num_explore):
    #         S.poses.append(self.get_random_free_pose())

    #     self.particlecloud = S
    
    # def update_particle_cloud(self, scan):
    #     """
    #     This should use the supplied laser scan to update the currentPoseWithCovariance
    #         | scan (sensor_msgs.msg.LaserScan): laser scan to use for update

    #      """
    #     #Augmented
    #     M = 1000                          # Number of particles to sample
    #     alpha_slow = 0.01
    #     alpha_fast = 0.1

    #     w_average = 0.0
        
    #     likelihoods = []
    #     for x in self.particlecloud.poses:
    #         likelihoods.append(self.sensor_model.get_weight(scan,x))
    #         w_average += self.sensor_model.get_weight(scan,x)/M
            


    #     weights = np.array(likelihoods)
    #     if np.sum(weights) > 0:
    #         weights /= np.sum(weights)
    #     else:
    #         weights.fill(1.0/len(weights))

    #     cdf = [weights[0]]
    #     for i in range(1,len(weights)):
    #         cdf.append(cdf[i-1] + weights[i])


    #     self.w_slow += alpha_slow*(w_average - self.w_slow)
    #     self.w_fast += alpha_fast*(w_average - self.w_fast)

    #     threshhold = random.uniform(0,1/M)

    #     k = 0                               # index of the particle being added 
    #     S = PoseArray()                        # final set with new weights   
    #     u = threshhold                   # threshhold array 
    #     for h in range(M):
    #         if(random.random() < (max(0.0, 1 - self.w_fast/self.w_slow))):
    #             S.poses.append(self.get_random_free_pose())
    #         else:
    #             while(u > cdf[k]):
    #                 k +=1
    #             new_pose = Pose()
    #             new_pose.position.x = self.particlecloud.poses[k].position.x + random.gauss(0,0.05)
    #             new_pose.position.y = self.particlecloud.poses[k].position.y + random.gauss(0,0.05)
    #             new_pose.position.z = self.particlecloud.poses[k].position.z
    #             new_pose.orientation = rotateQuaternion(self.particlecloud.poses[k].orientation, random.gauss(0,0.05))
    #             S.poses.append(new_pose)
    #             u += 1/M

    #     self.particlecloud = S


    def update_particle_cloud(self, scan):
        """
        This should use the supplied laser scan to update the currentPoseWithCovariance
            | scan (sensor_msgs.msg.LaserScan): laser scan to use for update

         """
            
        # Adaptive + Augmented
        m_min = 500
        m_max = 2000
        epsilon = 0.05
        z = 2.33
        bin_size = 0.0
        res_xy = 0.1
        res_theta = 0.17

        alpha_slow = 0.01
        alpha_fast = 0.15

        w_average = 0.0



        likelihoods = []
        for x in self.particlecloud.poses:
            likelihoods.append(self.sensor_model.get_weight(scan,x))
            w_average += self.sensor_model.get_weight(scan,x)/len(self.particlecloud.poses)

        weights = np.array(likelihoods)
        if np.sum(weights) > 0:
            weights /= np.sum(weights)
        else:
            weights.fill(1.0/len(weights))

        cdf = [weights[0]]
        for i in range(1,len(weights)):
            cdf.append(cdf[i-1] + weights[i])


        self.w_slow += alpha_slow*(w_average - self.w_slow)
        self.w_fast += alpha_fast*(w_average - self.w_fast)

                                    # index of the particle being added 
        S = PoseArray()                        # final set with new weights   
        Bins = set()
        n = 0
        k_new = 0
        self.N = m_max

        while(n < self.N or n < m_min) and n < m_max:
            k = 0  
            if(random.random() < (max(0.0, 1 - self.w_fast/self.w_slow))):
                S.poses.append(self.get_random_free_pose())
            else:
                u = random.random()   
                while(u > cdf[k]) and k < len(cdf) - 1:
                    k +=1
                new_pose = Pose()
                new_pose.position.x = self.particlecloud.poses[k].position.x + random.gauss(0,0.05)
                new_pose.position.y = self.particlecloud.poses[k].position.y + random.gauss(0,0.05)
                new_pose.position.z = self.particlecloud.poses[k].position.z
                new_pose.orientation = rotateQuaternion(self.particlecloud.poses[k].orientation, random.gauss(0,0.05))
                i_x = int(math.floor(new_pose.position.x/res_xy))
                i_y = int(math.floor(new_pose.position.y/res_xy))
                head = getHeading(new_pose.orientation)
                i_theta = int(math.floor(head/res_theta))
                bin_key = (i_x,i_y,i_theta)
                if(bin_key not in Bins):
                    Bins.add(bin_key)
                    k_new += 1
                    if(k_new > 1):
                        self.N = ((k_new-1)/epsilon)*((1- (2/(9*(k_new -1))) + (math.sqrt(2/(9*(k_new -1))))*z )**3)

                S.poses.append(new_pose)
                n += 1
        self.particlecloud = S



    def estimate_pose(self):
        """
        This should calculate and return an updated robot pose estimate based
        on the particle cloud (self.particlecloud).
        
        Create new estimated pose, given particle cloud
        E.g. just average the location and orientation values of each of
        the particles and return this.
        
        Better approximations could be made by doing some simple clustering,
        e.g. taking the average location of half the particles after 
        throwing away any which are outliers

        :Return:
            | (geometry_msgs.msg.Pose) robot's estimated pose.
         """
        
        clusters_cloud = self.particlecloud
        for i in range(400,0,-50):
            dist_to_particle = {}
            average_x = 0.0
            average_y = 0.0
            for p in clusters_cloud.poses:
                average_x += p.position.x/len(self.particlecloud.poses)
                average_y += p.position.y/len(self.particlecloud.poses)
            distances_from_average = []

            for p in clusters_cloud.poses:
                difference = math.sqrt((p.position.x - average_x)**2 + (p.position.y - average_y)**2)
                distances_from_average.append(difference)
                dist_to_particle[difference] = p

            distances_from_average.sort()

            new_pose_array = PoseArray()
            for j in range(i):
                new_pose_array.poses.append(dist_to_particle[distances_from_average[j]])
            clusters_cloud = new_pose_array


        average_overall_x = 0.0
        average_overall_y = 0.0
        average_overall_z = 0.0
        average_overall_orientation = Quaternion()
        average_overall_x_o = 0.0
        average_overall_y_o = 0.0
        average_overall_z_o = 0.0
        average_overall_w_o = 0.0

        for p in clusters_cloud.poses:
            average_overall_x += p.position.x/len(clusters_cloud.poses)
            average_overall_y += p.position.y/len(clusters_cloud.poses)
            average_overall_z += p.position.z/len(clusters_cloud.poses)
            average_overall_x_o += p.orientation.x/len(clusters_cloud.poses)
            average_overall_y_o += p.orientation.y/len(clusters_cloud.poses)
            average_overall_z_o += p.orientation.z/len(clusters_cloud.poses)
            average_overall_w_o += p.orientation.w/len(clusters_cloud.poses)

        pose_estimate = Pose()

        pose_estimate.position.x = average_overall_x
        pose_estimate.position.y = average_overall_y
        pose_estimate.position.z = average_overall_z
        pose_estimate.orientation.x = average_overall_x_o
        pose_estimate.orientation.y = average_overall_y_o
        pose_estimate.orientation.z = average_overall_z_o
        pose_estimate.orientation.w = average_overall_w_o
        
        return pose_estimate

    def get_random_free_pose(self):
        if self.occupancy_map is not None:
            info = self.occupancy_map.info
            # Extract dimensions and origin for clarity
            width, height, res = info.width, info.height, info.resolution
            ox, oy = info.origin.position.x, info.origin.position.y

            while True:
                # 1. Pick a random pixel index in the 1D data array
                # This is faster than picking meters and converting back
                idx = random.randint(0, len(self.occupancy_map.data) - 1)

                # 2. Check if that pixel is 0 (Free Space / White)
                if self.occupancy_map.data[idx] == 0:
                    # 3. Convert that 1D index back to 2D grid coordinates (gx, gy)
                    gx = idx % width
                    gy = idx // width
                    
                    # 4. Convert grid coordinates to world meters
                    rx = ox + (gx * res) + (res / 2.0) # Add half-res to center in cell
                    ry = oy + (gy * res) + (res / 2.0)

                    p = Pose()
                    p.position.x = rx
                    p.position.y = ry
                    p.orientation = rotateQuaternion(Quaternion(), random.uniform(0, 6.28))
                    return p

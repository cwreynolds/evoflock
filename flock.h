// -----------------------------------------------------------------------------
// 
//  flock.h -- new flock experiments
//
//  Flock class.
//
//  Contains a collection of Boids and manages a simulation run.
//
//  (Note: aspects of this class related to collecting metrics to be used for
//  optimization during a flock simulation run assume that a given Flock object
//  is used for only one run. Reusing a Flock object requires adding a "reset"
//  method.)
//
//  MIT License -- Copyright © 2023 Craig Reynolds
// 
//  Created by Craig Reynolds on February 1, 2024.
//  (Based on earlier C++ and Python versions.)
//  MIT License -- Copyright © 2024 Craig Reynolds
// -----------------------------------------------------------------------------

#pragma once
#include "Boid.h"
#include "dbscan.h"
#include "Draw.h"
#include "obstacle.h"
#include "Utilities.h"
#include "Vec3.h"

class Flock
{
private:
    // TODO move to bottom of class definition.
    FlockParameters fp_;
    BoidPtrList boids_;

    BoidInstanceList boid_instance_list_;
    util::AnimationClock animation_clock_;

    // TODO Parameters that may (or may not?) be better kept separate from FP.
    int boid_count_ = 200;
    double max_simulation_steps_ = std::numeric_limits<double>::infinity();
    bool fixed_time_step_ = false;
    int fixed_fps_ = 30;  // Should always be overwritten, should this be NaN?
    int seed_ = 1234567890;

    int total_stalls_ = 0;
    int cumulative_sep_fail_ = 0;   // separation fail: a pair of boids touch.

    util::Blender<double> fps_;
        
    // Pointers to all Obstacles in currently selected ObstacleSet.
    static inline ObstaclePtrList obstacles_;

    // Static collection of all known ObstacleSets. "O" cmd cycles through these.
    static inline std::vector<ObstacleSet> obstacle_sets_;

    // Currently selected boid's index in boids().
    int selected_boid_index_ = -1;
    
    // Accumulator for separation score of each Boid on each simulation step.
    double separation_score_sum_ = 0;

public:

    FlockParameters& fp() { return fp_; }
    const FlockParameters& fp() const { return fp_; }

    BoidInstanceList& boid_instance_list() { return boid_instance_list_; }
    const BoidInstanceList& boid_instance_list()const{return boid_instance_list_;}

    BoidPtrList& boids() { return boids_; }
    const BoidPtrList& boids() const { return boids_; }
    static ObstaclePtrList& obstacles() { return obstacles_; }
    static Draw& draw() { return Draw::getInstance(); }
    
    util::AnimationClock& clock() { return animation_clock_; }
    const util::AnimationClock& clock() const { return animation_clock_; }

    double max_simulation_steps() const { return max_simulation_steps_; }
    void set_max_simulation_steps(double mss) { max_simulation_steps_ = mss; }

    bool fixed_time_step() const { return fixed_time_step_; }
    void set_fixed_time_step(bool fts) { fixed_time_step_ = fts; }

    int fixed_fps() const { return fixed_fps_; }
    void set_fixed_fps(int ffps) { fixed_fps_ = ffps; }

    // Number of boids in Flock.
    int boid_count() const { return boid_count_; }
    void set_boid_count(int bc) { boid_count_ = bc; }
    
    // Total number of boid steps per completed flock sim.
    // (Getting the number SO FAR in an ongoing sim requires a different calc.)
    double boidStepPerSim() const
    {
        return fp().boidsPerFlock() * fp().maxSimulationSteps();
    }

    // TODO 20240131 since c++ has no keyword syntax, perhaps move to creating a
    // default Flock then using (eg) set_boid_count(500) to change things? Or
    // just list all of them in the call?!
    //
    // Yes for now, lets just skip args to the constructor to avoid worrying
    // about which parameters are or aren't included there. New answer: none are.
    //
    Flock()
    {
        // This will normally be overwritten, but set a default default.
        set_fixed_fps(30);
        clock().setFPS(fixed_fps());
        initializeStaticScene();
        //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
        // TODO 20260608 adjust centerMaxDist() to maintain constant boid density
        initCentroidMaxDistance();
        //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
    }

    // Run boids simulation.
    void run()
    {
        // Log the FlockParameters object, but only for interactive drawing mode
        if (draw().enable() and EF::usingGA()) { fp().print(); }

        set_fixed_fps(fp().getFPS());
        clock().setFPS(fp().getFPS());
        make_boids(boid_count(), fp().sphereRadius(), fp().sphereCenter());
        draw().beginAnimatedScene();
        while (still_running())
        {
            updateObstacleSetForGUI();
            updateSelectedBoidForGUI();
            clock().setFrameStartTime();
            // Run simulation steps "as fast as possible" or at fixed rate?
            bool afap = not (fixed_time_step() and draw().enable());
            double fd = clock().frameDuration();
            double fdt = clock().frameDurationTarget();
            double step_duration = afap ? fd : fdt;
            bool run_sim_this_frame = draw().runSimulationThisFrame();
            if (run_sim_this_frame)
            {
                draw().clearAnnotations();
                // TODO 20250509 this used to be "step_duration" which caused
                // the fly-slow-when-draw-is-turned-off bug. Have not tested
                // but it seems "if (not fixed_time_step() and draw().enable())"
                // then this should again be "step_duration", so the sim frame
                // time matched the draw frame time.
                fly_boids(fdt);
                update_fps();
            }
            // Draw all Boid bodies, whether sim was paused or not.
            draw().beginOneAnimatedFrame();
            for_all_boids([&](Boid* b){ b->draw_body();});
            selectedBoid()->drawAnnotationForBoidAndNeighbors();
            //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
            // TODO 20260618 change initial position to be throughout centroid

            if (EF::use_centroid_objective) { draw().addAnnotationAxes({}); }

            //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
            
            //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
            // TODO 20261124 WIP EF::predator_mode
            if (EF::predator_mode) { draw().addAnnotationAxes({}); }
            //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
            
            draw().addAnnotationsToAnimatedFrame();
            draw().aimAgent() = *selectedBoid();
            //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
            // TODO 20260414 wip on behavior for EF::use_centroid_objective

            if (EF::use_centroid_objective)
            {
                
                //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
                // TODO 20261104 can't mouse-drag camera
                
//                draw().cameraLookFrom() = {60, 60, 60};
                
                if (clock().frameCounter() == 0)
                {
                    draw().cameraLookFrom() = {60, 60, 60};
                }
                //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
                

                //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
                // TODO 20261011 replace Flock::centroid() with Flock::centroidOfCentroids()
                
//                draw().cameraLookAt() = centroid();
                draw().cameraLookAt() = centroidOfCentroids();

                //~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~
                // TODO 20261016 change centroid weighting from 0.3 to 0.7
                
                //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
                // TODO 20261104 can't mouse-drag camera
//                draw().cameraLookFrom() = {60, 60, 60};
                //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

                //~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~
                // TODO 20261115 add FP::murmCentroidBlend()

                //~    ~    ~    ~    ~    ~    ~    ~    ~    ~    ~    ~    ~
                // TODO 20261019 debug murmurations "init toward origin"
//                    Vec3 heading = selectedBoid()->forward() * 20;
//                    selectedBoid()->annotationLineOffset(heading, Color::red(), 0.1);
//    //                debugPrint(selectedBoid()->speed());
                //~    ~    ~    ~    ~    ~    ~    ~    ~    ~    ~    ~    ~    ~

                //~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~

                //~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~

                //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
            }
            //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
            draw().endOneAnimatedFrame();
            clock().sleepUntilEndOfFrame(afap ? 0 : step_duration);
            clock().measureFrameDuration(run_sim_this_frame);
            
            //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
            // TODO 20250702 yet another slow frame draw symptom
            if (clock().frameDuration() > 1.1 * clock().frameDurationTarget())
            {
                std::cout << "frameDuration() = "
                          << clock().frameDuration() << std::endl;
            }
            //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

        }
        draw().endAnimatedScene();
        printRunStats();
        if (max_simulation_steps() == std::numeric_limits<double>::infinity())
        {
            std::cout << log_prefix << "Exit at step: ";
            std::cout << clock().frameCounter() << std::endl;
        }
    }

    // Populate this flock by creating "count" boids with uniformly distributed
    // random positions inside a sphere with the given "radius" and "center".
    // Each boid has a uniformly distributed random orientation.
    void make_boids(int count, double radius, Vec3 center)
    {
        // TODO is this needed here? Maybe set up asserts to prove it is not?
        //      In fact, doesn't the no-args version proveably do nothing?!
        useObstacleSet();

        // Allocate default Boid instances.
        boid_instance_list().resize(boid_count());
        // Construct BoidPtrList.
        for (Boid& boid : boid_instance_list()) { boids().push_back(&boid); }
        
        // Set up each new Boid.
        for (Boid* boid : boids()) { initBoid(boid, radius, center, EF::RS()); }
        enforceObsBoidConstraintsDoNotCount();
    }

    // TODO this should be moved to private, perhaps given a more formal API.
    std::function<Vec3()> override_steer_function_ = nullptr;

    // Initialize the state and geometrical pose of a new Boid. It assumes that
    // simulation is happening inside the "BigSphere" obstacle. Probably should
    // be virtual to allow overloading it for other environments.
    void initBoid(Boid* boid, double radius, Vec3 center, RandomSequence& rs)
    {
        // Copy state from Flock to the given Boid.
        boid->set_fp(&fp());
        boid->set_draw(&draw());
        boid->setFlock(this);
        boid->set_flock_boids(&boids());
        boid->set_flock_obstacles(&obstacles());
        boid->override_steer_function_ = override_steer_function_;
                
        // Randomize the Boid's position and orientation.
        boid->set_ls(initBoidPose(radius, center, rs));

        // Probably unneeded since initial speed is zero, nevertheless:
        boid->setPreviousPosition(boid->position());
  
        // Init Boid speed to EF::default_target_speed.
        boid->setSpeed(EF::default_target_speed);

        //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
        // TODO 20260607 adjust centerMaxDist() to maintain constant boid density
        boid->setCentroidMaxDistance(centroidMaxDistance());
        //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
        
        //~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~
        // TODO 20260712 refactor nearest neighbors cache
        boid->fillNearestNeighborsCache();
        //~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~

    }

    // Random initial Boid "pose" (position and orientation). By default, they
    // will be in a spherical "clump" on the left/-x side of the big sphere
    // obstacle, pointing roughly toward the right/+x side.
    LocalSpace initBoidPose(double radius, Vec3 center, RandomSequence& rs)
    {
        auto initForward = [&]()
        {
            return Vec3(1,0,0) + (rs.random_point_in_unit_radius_sphere() * 0.1);
        };
        auto pointInClump = [&]()
        {
            // TODO "historically" the clump has been 1/3 the diameter of the big
            //      sphere obstacle, centered on the x axis, slid all the way to the
            //      "left" (-x) so the clump touches the leftmost part of big sphere.
            Vec3 center_of_clump = center + Vec3(radius * -0.66, 0, 0);
            Vec3 offset_in_clump = (rs.random_point_in_unit_radius_sphere() *
                                    radius * 0.33);
            return center_of_clump + offset_in_clump;
        };
        // Find random point inside big sphere but outside other obstacles.
        auto pointOutsideObstacles = [&]()
        {
            Vec3 point;
            for (int i = 0; i < 10; i++)
            {
                point = pointInClump();
                bool all_ok = true;
                for (auto& o : obstacles())
                {
                    if (o->isAgentViolatingConstraint(point, point))
                    {
                        all_ok = false;
                        break;
                    }
                }
                if (all_ok) { break; }
            }
            return point;
        };
              
        // For DomeAndGround / NoObstacle / BoxObstacle
        if (EF::murmuration_mode)
        {
            Vec3 rand_in_unit_sphere = rs.random_point_in_unit_radius_sphere();
            Vec3 position = rand_in_unit_sphere * centroidMaxDistance();
            Vec3 heading = rs.randomUnitVector();
            // Early return for murmuration_mode
            return LocalSpace::fromTo(position, position + heading);
        }
        
        //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
        // TODO 20261124 WIP EF::predator_mode
        
//            if (EF::predator_mode)
//            {
//    //            Vec3 heading = Vec3(1,
//    //                                rs.frandom2(-1, 1),
//    //                                rs.frandom2(-1, 1)).normalize();
//                Vec3 heading = rs.random_unit_vector();
//                Vec3 position = rs.random_point_in_unit_radius_sphere() * radius;
//                // Early return for predator_mode
//                return LocalSpace::fromTo(position, position + heading);
//            }
        
        
        if (EF::predator_mode)
        {
            Vec3 heading = rs.random_unit_vector();
            
            // perhaps I want to use a density objective like in murm?
//            Vec3 position = rs.random_point_in_unit_radius_sphere() * radius;
//            Vec3 position = rs.random_point_in_unit_radius_sphere() * 30;
//            Vec3 position = rs.random_point_in_unit_radius_sphere() * 20;
//            Vec3 position = rs.random_point_in_unit_radius_sphere() * 10;
//            Vec3 position = rs.random_point_in_unit_radius_sphere() * 30;
//            Vec3 position = rs.random_point_in_unit_radius_sphere() * 40;
            Vec3 position = rs.random_point_in_unit_radius_sphere() * 35;

            // Early return for predator_mode
            return LocalSpace::fromTo(position, position + heading);
        }

        //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~

        return LocalSpace::fromTo(pointOutsideObstacles(), initForward());
    }
    
    
    // For murmuration, adjust centroid max distance to maintain constant boid
    // density in "sphere".
    //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
    // TODO 20260618 change initial position to be throughout centroid
//    double centroid_max_distance_ = FlockParameters().boidsPerFlock();
    double centroid_max_distance_ = 0;
    //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
    double centroidMaxDistance() const { return centroid_max_distance_; }
    
    //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
    // TODO 20261105 make centroid_max_distance_ an evolvable param

//        void initCentroidMaxDistance()
//        {
//            if (EF::murmuration_mode)
//            {
//                //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
//                // TODO 20260619 revert density maintenance, just use original radius
//
//    //            FlockParameters fp;
//    //            double r = fp.sphereRadius();
//    //            double v = shape::Sphere::volumeFromRadius(r);
//    //            double bpf_big = 2000;
//    //            double bpf_ratio = fp.boidsPerFlock() / bpf_big;
//    //            double v2 = v * bpf_ratio;
//    //            double r2 = shape::Sphere::radiusFromVolume(v2);
//    //            centroid_max_distance_ = r2;
//
//                //~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~
//                // TODO 20261009 experimental adjustment for per_boid_centroid_mode
//
//    //            centroid_max_distance_ = fp().sphereRadius();
//                // TODO QQQ looking for more "clumpier" structure.
//    //            centroid_max_distance_ = fp().sphereRadius() / 3;
//    //            centroid_max_distance_ = fp().sphereRadius() * 0.6;
//    //            centroid_max_distance_ = fp().sphereRadius() * 0.8;
//
//
//                //~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~
//                // TODO 20261011 replace Flock::centroid() with Flock::centroidOfCentroids()
//
//    //            centroid_max_distance_ = fp().sphereRadius() * 0.8;
//    //            centroid_max_distance_ = fp().sphereRadius() * 0.4;
//
//                // 20261011_ga_murm_pbc_for_cent_dist_score_b
//    //            centroid_max_distance_ = fp().sphereRadius() * 0.6;
//    //            centroid_max_distance_ = fp().sphereRadius() * 0.4;
//
//                // 20261012_ga_murm_pbc_for_cent_dist_score
//    //            centroid_max_distance_ = fp().sphereRadius() * 0.4;
//    //            centroid_max_distance_ = fp().sphereRadius() * 0.5;
//
//                //~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~
//                // 20261013_ga_murm_pbc_for_cent_dist_score
//
//    //            centroid_max_distance_ = fp().sphereRadius() * 0.5;
//    //            centroid_max_distance_ = fp().sphereRadius() * 1.0;
//    //            centroid_max_distance_ = fp().sphereRadius() * 0.6;
//
//
//                //~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~
//                // 20261014_ga_murm_pbc_for_cent_dist_score_08
//
//                // why can't I get back to 20261009 ga murm pbc x2
//                // see https://www.youtube.com/watch?v=EhBIGjCVx7E
//
//    //            centroid_max_distance_ = fp().sphereRadius() * 0.6;
//    //            centroid_max_distance_ = fp().sphereRadius() * 0.8;
//
//                //~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~
//                // TODO 20261015 blend per_boid_centroid with centroidOfCentroids()
//
//    //            centroid_max_distance_ = fp().sphereRadius() * 0.8;
//    //            centroid_max_distance_ = fp().sphereRadius() * 0.6;
//
//                //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
//                // TODO 20261017 tweaks to centroid_blend and max_dist scale.
//
//    //            centroid_max_distance_ = fp().sphereRadius() * 0.6;
//
//                // TODO 20261017 should be subject evolutionary optimization.
//    //            double cent_max_dist_scale = 0.6;
//    //            double cent_max_dist_scale = 0.8;
//
//                // TODO 20261017 cent_max_dist_scale from 0.8 to 0.6
//    //            double cent_max_dist_scale = 0.6;
//
//                //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
//                // TODO 20261105 make centroid_max_distance_ an evolvable param
//
//    //            // TODO 20261018 cent_max_dist_scale from 0.6 to 0.7
//    //            double cent_max_dist_scale = 0.7;
//    //            centroid_max_distance_ = fp().sphereRadius() * cent_max_dist_scale;
//
//                centroid_max_distance_ = fp().murmMaxDistance();
//
//                //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
//
//                //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
//
//                //~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~
//
//                //~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~
//
//                //~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~
//
//                //~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~
//
//                //~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~
//
//                //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
//            }
//        }

    
    void initCentroidMaxDistance()
    {
        if (EF::murmuration_mode)
        {
            centroid_max_distance_ = fp().murmMaxDistance();
        }
    }

    //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~

    // Collect flock curvature stats
    double min_curvature_ = +std::numeric_limits<double>::infinity();
    double max_curvature_ = -std::numeric_limits<double>::infinity();
    double sum_curvature_ = 0;
    void collectCurvatureStats()
    {
        auto ccs = [&](Boid* b)
        {
            double c = b->getPathCurvature();
            min_curvature_ = std::min(c, min_curvature_);
            max_curvature_ = std::max(c, max_curvature_);
            sum_curvature_ += c;
        };
        for_all_boids(ccs);
    }

    // Fly each boid in flock for one simulation step. Consists of two sequential
    // steps to avoid artifacts from order of boids. First a "sense/plan" phase
    // which computes the desired steering based on current state. Then an "act"
    // phase which actually moves the boids. Finally statistics are collected.
    void fly_boids(double time_step)
    {
        //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
        // TODO 20260618 change initial position to be throughout centroid
//        if (EF::murmuration_mode and
//            (clock().frameCounter() % 50) == 0)
//        {
//            debugPrint(selectedBoid()->speed());
//        }
        //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

        for_all_boids([&](Boid* b){ b->plan_next_steer();});
        for_all_boids([&](Boid* b){ b->apply_next_steer(time_step);});
        enforceObsBoidConstraints();
        
        if (EF::use_separate_objective ) { recordSeparationScorePerStep(); }
        if (EF::use_speed_objective    ) { recordSpeedScorePerStep();      }
        if (EF::use_curvature_objective) { collectCurvatureStats();        }
        if (EF::use_alignment_objective) { recordAlignmentScorePerStep();  }
        if (EF::use_cluster_objective  ) { recordClusterScorePerStep();    }
        if (EF::use_centroid_objective ) { recordCentroid(time_step); }
        //~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~
        // TODO 20261125 new, more formal, density objective for predator_mode
        if (EF::use_density_objective  ) { recordPerStepDensityScore(); }
        //~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~
        
        //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
        // TODO 20261127 WIP on "isolated boid" for predator_mode
        if (EF::use_isolation_objective) { recordIsolationScorePerStep(); }
        //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~

        //~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~
        // TODO 20261130 WIP on new "local_centroid" for predator_mode.
        if (EF::use_local_centroid_objective) { recordLocalCentroidScorePerStep(); }
        //~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~
    }

    //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
    // TODO 20261020 bring back DonutHoleAxisChange annotation
    
//    void xxxTrackDonutHoleAxisChanges()
//    {
//        Vec3 sum_of_cross_prods;
//        auto per_boid_donut_axis = [&](Boid* b)
//        {
//            auto nn = b->nearestNeighbor();
//            Vec3 cross_neighbor = Vec3::cross(b->forward(), nn.forward());
//            sum_of_cross_prods += cross_neighbor;
//        };
//        for_all_boids(per_boid_donut_axis);
//        
//        Vec3 donut_hole_axis = sum_of_cross_prods.normalize();
//        
//        double delta_axis_angle = Vec3::angle_between(donut_hole_axis,
//                                                      previous_donut_hole_axis_);
//        // std::cout << delta_axis_angle << std::endl;
//        previous_donut_hole_axis_ = donut_hole_axis;
//        
//        double enough_jiggle = 0.20;
//        if (delta_axis_angle > enough_jiggle) { total_anti_donut_good_steps_++; }
//    }

    //~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~

    // TODO 20261107 restore "anti donut hole" score, but less strict

//        void xxxTrackDonutHoleAxisChanges()
//        {
//            Vec3 sum_of_cross_prods;
//            auto per_boid_donut_axis = [&](Boid* b)
//            {
//                auto nn = b->nearestNeighbor();
//                Vec3 cross_neighbor = Vec3::cross(b->forward(), nn.forward());
//                sum_of_cross_prods += cross_neighbor;
//            };
//
//            // TODO 20261020 do a simple loop to avoid multi-threaded count issues?
//            //        for_all_boids(per_boid_donut_axis);
//            for (Boid* b : boids()) { per_boid_donut_axis(b); }
//
//
//            Vec3 donut_hole_axis = sum_of_cross_prods.normalize();
//
//            double delta_axis_angle = Vec3::angle_between(donut_hole_axis,
//                                                          previous_donut_hole_axis_);
//            // std::cout << delta_axis_angle << std::endl;
//            previous_donut_hole_axis_ = donut_hole_axis;
//
//    //            double enough_jiggle = 0.20;
//    //    //        double enough_jiggle = 0.50;
//    //    //        double enough_jiggle = 0.30;
//    //            if (delta_axis_angle > enough_jiggle) { total_anti_donut_good_steps_++; }
//
//    //        double jiggle_threshold = 0.20;  // in radians
//            double jiggle_threshold = 0.30;  // in radians
//            bool enough_jiggle = delta_axis_angle > jiggle_threshold;
//            if (enough_jiggle) { total_anti_donut_good_steps_++; }
//
//
//            // TODO 20261020  bring back annotation
//            if (show_annotation_for_anti_donut_hole_)
//            {
//                Vec3 ep = sum_of_cross_prods.normalize() * 50;
//    //            Color c1 = Color::orange();
//    //            Color c2 = Color::white() - Color::orange();
//                Color color = enough_jiggle ? Color::green() : Color::red();
//
//    //            if (delta_axis_angle < enough_jiggle) { c1 = Color::black(); c2 = c1; }
//
//
//                Vec3 coc = centroidOfCentroids();
//    //            draw().addAnnotationLine(centroid(), centroid() + ep, c1, 0.2);
//    //            draw().addAnnotationLine(centroid(), centroid() - ep, c2, 0.2);
//    //            draw().addAnnotationLine(coc, coc + ep, c1, 0.2);
//    //            draw().addAnnotationLine(coc, coc - ep, c2, 0.2);
//                draw().addAnnotationLine(coc, coc + ep, color, 0.2);
//                draw().addAnnotationLine(coc, coc - ep, color, 0.2);
//            }
//        }
    
    void xxxTrackDonutHoleAxisChanges()
    {
        Vec3 sum_of_cross_prods;
        auto per_boid_donut_axis = [&](Boid* b)
        {
            auto nn = b->nearestNeighbor();
            Vec3 cross_neighbor = Vec3::cross(b->forward(), nn.forward());
            sum_of_cross_prods += cross_neighbor;
        };
        
        // TODO 20261020 do a simple loop to avoid multi-threaded count issues?
        //        for_all_boids(per_boid_donut_axis);
        for (Boid* b : boids()) { per_boid_donut_axis(b); }
        
        
        Vec3 donut_hole_axis = sum_of_cross_prods.normalize();
        
        double delta_axis_angle = Vec3::angle_between(donut_hole_axis,
                                                      previous_donut_hole_axis_);
        // std::cout << delta_axis_angle << std::endl;
        previous_donut_hole_axis_ = donut_hole_axis;
              
//        double jiggle_threshold = 0.20;  // in radians
//        double jiggle_threshold = 0.30;  // in radians
//        double jiggle_threshold = 0.20;  // in radians
        //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
        // TODO 20261108 jiggle_threshold from 0.10 to 0.05
//        double jiggle_threshold = 0.10;  // in radians
        //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
        // TODO 20261114 smaller pop for murm in viz_prev

//        double jiggle_threshold = 0.05;  // in radians
        double jiggle_threshold = 0.10;  // in radians

        //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
        //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
        bool enough_jiggle = delta_axis_angle > jiggle_threshold;
        if (enough_jiggle) { total_anti_donut_good_steps_++; }
        
        // TODO 20261020  bring back annotation
        if (show_annotation_for_anti_donut_hole_)
        {
            Vec3 ep = sum_of_cross_prods.normalize() * 50;
            Color color = enough_jiggle ? Color::green() : Color::red();
            Vec3 coc = centroidOfCentroids();
            draw().addAnnotationLine(coc, coc + ep, color, 0.2);
            draw().addAnnotationLine(coc, coc - ep, color, 0.2);
        }
    }

    //~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~


    bool show_annotation_for_anti_donut_hole_ = true;
    
    //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

    double total_anti_donut_good_steps_ = 0;

    // Normalized tangent to donut hole axis from previous simulation step.
    Vec3 previous_donut_hole_axis_;

    //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
    // TODO 20251122 all ops return Vec3, Scalar values all constants
    static inline double max_steer_mag = 0;
    //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~

    // Print a one line summary of metrics from this flock simulation.
    void printRunStats() const
    {
        grabPrintLock_evoflock();
        std::cout << log_prefix;
        std::cout << "obs_collisions = ";
        std::cout << getTotalObstacleCollisions();
        std::cout << ", separation_score_sum_ = ";
        std::cout << int(separation_score_sum_);
        double average_speed = averageSpeedPerBoidStep();
        std::cout << std::format(", average speed = {:.3}", average_speed);
        std::cout << std::format(", speedScore() = {:.3}", speedScore());
        if (EF::use_curvature_objective)
        {
            double ac = sum_curvature_ / boidStepPerSim();
            std::cout << std::format(", minc={:.3}", min_curvature_);
            std::cout << std::format(", c={:.3}", ac);
            std::cout << std::format(", maxc={:.3}", max_curvature_);
        }
        //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
        // TODO 20251122 all ops return Vec3, Scalar values all constants
        
        double sum_of_force = selectedBoid()->sum_steer_mag_for_all_steps;
        double average_force = sum_of_force / max_simulation_steps();
        if (max_steer_mag < average_force) { max_steer_mag = average_force; }
//        std::cout << std::format(", average force = {:.3}", average_force);
//        std::cout << std::format(", max force = {:.3}", max_steer_mag);
        
        //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
        std::cout << std::endl;
    }

    // Get total of all recorded obstacle collisions: sum all Boid's counts.
    int getTotalObstacleCollisions() const
    {
        int sum = 0;
        for (auto b : boids()) { sum += b->getObsCollisionCount(); }
        return sum;
    }

    // Given a unit fitness scores (on [0,1]), and an emphasis factor (also on
    // [0,1]), push down low and mid range scores. Uses a piecewise linear "knee"
    // curve, something like exponentiating: 0→0, 1→1, but 0.5 goes to something
    // less than 0.5.  TODO 20250427 should this be in Utilities?
    static double emphasizeHighScores(double unit_score, double emphasis)
    {
        //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
        // TODO 20250601 saw this fail today, but no clue about the bad value.
        if (not util::between(unit_score, 0, 1)) { debugPrint(unit_score); }
        assert(util::between(unit_score, 0, 1));
        assert(util::between(emphasis, 0, 1));
        //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
        double x = util::interpolate(emphasis, 0.5, 1.0);  // knee x
        double y = util::interpolate(emphasis, 0.5, 0.0);  // knee y
        return (unit_score < x ?
                util::remap_interval(unit_score, 0, x, 0, y) :
                util::remap_interval(unit_score, x, 1, y, 1));
    }

    // Return a unit fitness component: quality of obstacle avoidance.
    double obstacleCollisionsScore() const
    {
        double count = getTotalObstacleCollisions();
        double non_coll_steps = boidStepPerSim() - count;
        double norm_non_coll_steps = non_coll_steps / boidStepPerSim();
        // Apply a very high exponent to ignore all but nearly perfect scores.
        return std::pow(norm_non_coll_steps, 500);
    }

    //~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~
    // TODO 20250511 maybe move to utility.h if kept
    // rename args and vars, this version parrots recordSeparationScorePerStep()
    // would it be any better to pass in a vector of Pair(x,y)s?
    
    static
    double parameterToWeightWithRamps(double parameter,
                                      const std::vector<double>& d,
                                      const std::vector<double>& s)
    {
        double score = 0;
        for (int i = 1; i < d.size(); i++)
        {
            int j = i - 1;
            if (util::between(parameter, d[j], d[i]))
            {
                score = util::remap_interval(parameter, d[j], d[i], s[j], s[i]);
            }
        }
        return score;
    }
    
    //~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~

    // Called each simulation step, records stats for the separation score.
    void recordSeparationScorePerStep()
    {
        //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
        // TODO 20261116 does this tweak actually help? Try without it.
        
//        bool mm = EF::murmuration_mode;
//        // Piecewise linear function of distance to score
//        std::vector<double> d = {0.0, 1.5, 2.0, 4.0, 6.0};
//        std::vector<double> s = {0.0, 0.0, 1.0, 1.0, 0.0};
//        // Tiny tweak for murmuration mode. Test if this can always be used.
//        if (mm) {           d = {0.0, 1.5, 2.0, 5.0, 6.0}; }
  
//        bool mm = EF::murmuration_mode;
        // Piecewise linear function of distance to score
        std::vector<double> d = {0.0, 1.5, 2.0, 4.0, 6.0};
        std::vector<double> s = {0.0, 0.0, 1.0, 1.0, 0.0};
//        // Tiny tweak for murmuration mode. Test if this can always be used.
//        if (mm) {           d = {0.0, 1.5, 2.0, 5.0, 6.0}; }

        //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
        // TODO 20261117 restore require alignment recordSeparationScorePerStep()
        
//            for (auto b : boids())
//            {
//                double distance = b->distanceToNearestNeighbor();
//                double score = parameterToWeightWithRamps(distance, d, s);
//                b->xxx_temp_separation_score = score;  // temp for annotation
//    //            if ((not mm) or b->roughlyParallelNearestNeighbor())
//    //            {
//    //                separation_score_sum_ += score;
//    //            }
//                separation_score_sum_ += score;
//            }
      
        //~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~
        // TODO 20261118 zero sep score if align cos is < 0, ramp to 1 at align
        
//            for (auto b : boids())
//            {
//                double distance = b->distanceToNearestNeighbor();
//                double score = parameterToWeightWithRamps(distance, d, s);
//                b->xxx_temp_separation_score = score;  // temp for annotation
//
//    //    //            if ((not mm) or b->roughlyParallelNearestNeighbor())
//    //    //            {
//    //    //                separation_score_sum_ += score;
//    //    //            }
//    //                separation_score_sum_ += score;
//
//                // TODO 20261117 note roughlyParallelNearestNeighbor() now unused.
//
//                if (EF::murmuration_mode)
//                {
//                    Vec3 nn_forward = b->nearestNeighbor().forward();
//                    double dot_forwards = Vec3::dot(b->forward(), nn_forward);
//                    score *= util::remap_interval(dot_forwards, -1, 1, 0, 1) ;
//                }
//
//                separation_score_sum_ += score;
//
//            }

        // TODO 20261117 note roughlyParallelNearestNeighbor() now unused.
        for (auto b : boids())
        {
            double distance = b->distanceToNearestNeighbor();
            double score = parameterToWeightWithRamps(distance, d, s);
            if (EF::murmuration_mode)
            {
                Vec3 nn_forward = b->nearestNeighbor().forward();
//                double dot_forwards = Vec3::dot(b->forward(), nn_forward);
//                score *= util::remap_interval(dot_forwards, -1, 1, 0, 1) ;
                score *= util::clip01(Vec3::dot(b->forward(), nn_forward));
            }
            separation_score_sum_ += score;

            b->xxx_temp_separation_score = score;  // temp for annotation
        }

        //~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~

        //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~

        //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
    }

    // Return a unit fitness component: maintaining proper separation distance.
    double separationScore() const
    {
        double average_score = separation_score_sum_ / boidStepPerSim();
        return average_score;
    }


    // Accumulators for speed score.
    // TODO Relocate in file?
    double sum_of_speeds_over_all_boid_steps_ = 0;
    double sum_of_speed_scores_over_all_boid_steps_ = 0;

    // Called each simulation step, records stats for the speed score.
    void recordSpeedScorePerStep()
    {
        for (auto b : boids())
        {
            // Sum used for average speed over entire run.
            sum_of_speeds_over_all_boid_steps_ += b->speed();
            
            // Sum scores for "speed is in correct range".
            // TODO TEMP WARNING FIX -- raw inline constants.
            double score = parameterToWeightWithRamps(b->speed(),
                                                      {15, 19, 21, 25},
                                                      { 0,  1,  1,  0});
            sum_of_speed_scores_over_all_boid_steps_ += score;
        }
    }

    // Added to try experimental curriculum learning.
    double fractionOfSimulationElapsed() const
    {
        return double(clock().frameCounter()) / fp().maxSimulationSteps();
    }
    
    //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
    // TODO 20261005 remove unused Boid::centroidVelocity()

//    Vec3 centroid_;
//    Vec3 centroid_velocity_;
//    // Current average position of all boids in flock.
//    Vec3 centroid() const { return centroid_; }
//    // Centroid's velocity based on difference since previous simulation step.
//    Vec3 centroidVelocity() const { return centroid_velocity_; }
    
//        Vec3 centroid_;
//    //    Vec3 centroid_velocity_;
//        // Current average position of all boids in flock.
//        Vec3 centroid() const { return centroid_; }
//    //    // Centroid's velocity based on difference since previous simulation step.
//    //    Vec3 centroidVelocity() const { return centroid_velocity_; }

    //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
    // TODO 20261011 replace Flock::centroid() with Flock::centroidOfCentroids()
    
//    // Current average position of all boids in flock.
//    Vec3 centroid_;
//    Vec3 centroid() const { return centroid_; }

    // Current average of all per-boid's centroids
    Vec3 centroid_of_centroids_;
    Vec3 centroidOfCentroids() const { return centroid_of_centroids_; }

    //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~

    //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

    
    //~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~
    // TODO 20260530 make centroidScore() reward uniform distribution


    // Sum up weighted scores for every boid-step.
    double sum_of_centroid_distance_score_ = 0;

    // For murmuration, sum over all boid-steps, of the manifold distance score.
    double sum_of_boid_manifold_score_ = 0;
    
    
    //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
    // TODO 20260905 refactor Flock::recordCentroid() to use for_all_boids().
    //               On second thought, a lot of this is just adding up a stat
    //               over all boids which is not thread-safe (due to overwrite)
    //               and making it thread safe will probably use up the
    //               advantage of parallel threads.

    void recordCentroid(double time_step)
    {
        //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
        // TODO 20261005 remove unused Boid::centroidVelocity()

//        Vec3 sum_of_boid_positions;
//        for (auto b : boids()) { sum_of_boid_positions += b->position(); }
//        Vec3 average_position = sum_of_boid_positions / boids().size();
//        centroid_velocity_ = (average_position - centroid_) / time_step;
//        centroid_ = average_position;
//
//        // Set centroid values in each boid.
//        for (auto b : boids()) {b->setCentroids(centroid_, centroid_velocity_);}

        
//            Vec3 sum_of_boid_positions;
//            for (auto b : boids()) { sum_of_boid_positions += b->position(); }
//            Vec3 average_position = sum_of_boid_positions / boids().size();
//    //        centroid_velocity_ = (average_position - centroid_) / time_step;
//            centroid_ = average_position;
//
//            // Set centroid values in each boid.
//    //        for (auto b : boids()) {b->setCentroids(centroid_, centroid_velocity_);}
//
//            for (auto b : boids()) {b->setCentroid(centroid_);}

        
        //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
        // TODO 20261011 replace Flock::centroid() with Flock::centroidOfCentroids()

        if (EF::per_boid_centroid_mode)
        {
            // Update the per-boid estimated centroid.
            for (auto b : boids()) {b->updateEstimatedCentroid();}
            
            
            //~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~
            // TODO 20261113 turn off manifold, allow slightly lower density

//                // TODO QQQ very temp experiment
//                // set flock's centroid to average of boid centroids
//                Vec3 sum_of_boid_centroids;
//    //            for (auto b : boids()) { sum_of_boid_centroids += b->centroid(); }
//                for (auto b : boids()) { sum_of_boid_centroids += b->centroid(); }
//    //            centroid_ = sum_of_boid_centroids / boids().size();
//                centroid_of_centroids_ = sum_of_boid_centroids / boids().size();
            
            Vec3 sum_of_boid_positions;
            for (auto b : boids()) { sum_of_boid_positions += b->position(); }
            centroid_of_centroids_ = sum_of_boid_positions / boids().size();

            //~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~

            
            //~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~
            // TODO 20261021 prototype flock density determination
            
//            double max_flock_radius = 0;
//            for (auto b : boids())
//            {
//                // distance from boid to flock's centroidOfCentroids().
//                double bcd = (b->position() - centroidOfCentroids()).length();
//                if (max_flock_radius < bcd) { max_flock_radius = bcd; }
//            }
            
            //~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~
            // TODO 20261022 experiment with metric for (inverse?) flock density
            
            //~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~
            // TODO 20261102 wip flock density score.
            
//            shape::Sphere flock_sphere(centroidOfCentroids(), max_flock_radius);
//            double flock_volume = flock_sphere.volume();
//            double flock_density = boids().size() / flock_volume; //boids per m³
//            
//            if ((clock().frameCounter() % 100) == 99)
//            {
//                std::cout << clock().frameCounter();
//                std::cout << ": m³ per boid = " << 1 / flock_density << std::endl;
//            }
            
//            total_density_score_ += perStepDensityScore();
            recordPerStepDensityScore();

            //~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~

            //~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~

            //~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~
        }
        else
        {
            Vec3 sum_of_boid_positions;
            for (auto b : boids()) { sum_of_boid_positions += b->position(); }
            Vec3 average_position = sum_of_boid_positions / boids().size();
            centroid_of_centroids_ = average_position;

            // Set centroid values in each boid.
            for (auto b : boids()) {b->setCentroid(centroid_of_centroids_);}
        }

        //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~

        //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

        for (auto b : boids())
        {
            sum_of_centroid_distance_score_ += perBoidCentroidDistanceScore(b);
        }
        
//        for (auto b : boids())
//        {
//            shape::Plane plane = b->getNeighborPlane();
//            double distance = plane.pointToSurfaceDistance(b->position());
//            double max = 3; // TODO inline constant, in diameters
//            double score = util::remap_interval_clip(distance, 0, max, 1, 0);
//            sum_of_boid_manifold_score_ += score;
//        }

        //~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~
        // TODO 20261109 try bringing back manifold

//        if (not EF::per_boid_centroid_mode)
//        {
//            for (auto b : boids())
//            {
//                shape::Plane plane = b->getNeighborPlane();
//                double distance = plane.pointToSurfaceDistance(b->position());
//                double max = 3; // TODO inline constant, in diameters
//                double score = util::remap_interval_clip(distance, 0, max, 1, 0);
//                sum_of_boid_manifold_score_ += score;
//            }
//        }
  
        for (auto b : boids())
        {
            shape::Plane plane = b->getNeighborPlane();
            double distance = plane.pointToSurfaceDistance(b->position());
            double max = 3; // TODO inline constant, in diameters
            double score = util::remap_interval_clip(distance, 0, max, 1, 0);
            sum_of_boid_manifold_score_ += score;
        }
        //~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~

        
        //~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~
        // TODO 20261107 try without "anti donut hole" score;

        //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
        // TODO 20261112 bring back anti-donut

//        xxxTrackDonutHoleAxisChanges();
        xxxTrackDonutHoleAxisChanges();

        //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

        //~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~
    }

    //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~

    //~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~
    // TODO 20261102 wip flock density score.
    
    double total_density_score_ = 0;
    
    //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
    // TODO 20261121 after add curvature, increase density
    
//        void recordPerStepDensityScore()
//        {
//            double max_flock_radius = 0;
//            for (auto b : boids())
//            {
//                // distance from boid to flock's centroidOfCentroids().
//                double bcd = (b->position() - centroidOfCentroids()).length();
//                if (max_flock_radius < bcd) { max_flock_radius = bcd; }
//            }
//
//            shape::Sphere flock_sphere(centroidOfCentroids(), max_flock_radius);
//            double flock_volume = flock_sphere.volume();
//            //~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~
//            // TODO 20261110 make murmManifoldStrength an evolvable param
//    //        double flock_density = boids().size() / flock_volume; //boids per m³
//    //        double cubic_meter_per_boid = 1 / flock_density;
//            double density = boids().size() / flock_volume; //boids per m³
//            double cubic_meter_per_boid = 1 / density;
//            //~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~
//
//    //        double score = parameterToWeightWithRamps(cubic_meter_per_boid,
//    //                                                  {0, 500, 1500, 2000},
//    //                                                  {0,   1,    1,    0});
//
//            //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
//            // TODO 20261107 I think I having a hard time adjusting hyperparameters
//
//            //~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~
//            // TODO 20261110 make murmManifoldStrength an evolvable param
//
//    //            double score = parameterToWeightWithRamps(cubic_meter_per_boid,
//    //    //                                                {0, 300, 500, 1000, 1200},
//    //                                                      {0, 300, 500,  700,  900},
//    //                                                      {0,   0,   1,    1,    0});
//
//            // XXX 1/300 = 0.0033
//            // XXX 1/500 = 0.0020
//            // XXX 1/700 = 0.0014
//            // XXX 1/900 = 0.0011
//
//    //        std::vector<double> cmpb      = {0, 300, 500,  700,  900};
//    //        std::vector<double> scores    = {0,   0,   1,    1,    0};
//
//    //        std::vector<double> densities = {0, 0.0011, 0.0014, 0.0020, 0.0033};
//    //        std::vector<double> scores    = {0, 0,      1,      1,      0};
//
//            //~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~
//            // TODO 20261111 overnight run was not dense enough: 0.002 to 0.003
//
//    //        std::vector<double> densities = {0, 0.0010, 0.0020, 0.0040, 0.0050};
//    //        std::vector<double> scores    = {0, 0,      1,      1,      0};
//    //        double score = parameterToWeightWithRamps(density, densities, scores);
//
//            //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
//            // TODO 20261112 bring back anti-donut
//
//    //    //      std::vector<double> densities = {0, 0.0010, 0.0020, 0.0040, 0.0050};
//    //            std::vector<double> densities = {0, 0.0025, 0.0035, 0.0055, 0.0065};
//    //            std::vector<double> scores    = {0, 0,      1,      1,      0};
//    //            double score = parameterToWeightWithRamps(density, densities, scores);
//
//            //~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~
//            // TODO 20261113 turn off manifold, allow slightly lower density
//
//    //    //      std::vector<double> densities = {0, 0.0025, 0.0035, 0.0055, 0.0065};
//    //            std::vector<double> densities = {0, 0.0035, 0.0045, 0.0055, 0.0065};
//    //            std::vector<double> scores    = {0, 0,      1,      1,      0};
//    //            double score = parameterToWeightWithRamps(density, densities, scores);
//
//    //    //      std::vector<double> densities = {0, 0.0025, 0.0035, 0.0055, 0.0065};
//    //    //      std::vector<double> densities = {0, 0.0035, 0.0045, 0.0055, 0.0065};
//    //            std::vector<double> densities = {0, 0.0030, 0.0040, 0.0055, 0.0065};
//    //            std::vector<double> scores    = {0, 0,      1,      1,      0};
//    //            double score = parameterToWeightWithRamps(density, densities, scores);
//
//
//            //~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~
//            // TODO 20261114 increase low end of target range -- so increase density
//
//    //            // TODO 20261113 at 10:15pm:
//    //    //      std::vector<double> densities = {0, 0.0030, 0.0040, 0.0055, 0.0065};
//    //            std::vector<double> densities = {0, 0.0025, 0.0035, 0.0055, 0.0065};
//    //            std::vector<double> scores    = {0, 0,      1,      1,      0};
//    //            double score = parameterToWeightWithRamps(density, densities, scores);
//
//            //~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~
//            // TODO 20261117 try reducing density
//
//    //    //      std::vector<double> densities = {0, 0.0030, 0.0040, 0.0055, 0.0065};
//    //    //      std::vector<double> densities = {0, 0.0025, 0.0035, 0.0055, 0.0065};
//    //            std::vector<double> densities = {0, 0.0030, 0.0040, 0.0055, 0.0065};
//    //            std::vector<double> scores    = {0, 0,      1,      1,      0};
//    //            double score = parameterToWeightWithRamps(density, densities, scores);
//
//    //      std::vector<double> densities = {0, 0.0030, 0.0040, 0.0055, 0.0065};
//            std::vector<double> densities = {0, 0.0020, 0.0030, 0.0055, 0.0065};
//            std::vector<double> scores    = {0, 0,      1,      1,      0};
//            double score = parameterToWeightWithRamps(density, densities, scores);
//
//            //~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~
//
//            //~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~
//
//            //~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~
//
//            //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
//
//            //~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~
//
//            //~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~
//
//            //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
//
//            if ((clock().frameCounter() % 100) == 99)
//            {
//                std::cout << "    " << clock().frameCounter();
//                std::cout << ": flock density = " << density;
//                std::cout << "  m³ per boid = " << cubic_meter_per_boid;
//                std::cout << "  score = " << score;
//                std::cout << std::endl;
//            }
//
//            total_density_score_ += score;
//        }

    //~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~
    // TODO 20261125 new, more formal, density objective for predator_mode

//        void recordPerStepDensityScore()
//        {
//            double max_flock_radius = 0;
//            for (auto b : boids())
//            {
//                // distance from boid to flock's centroidOfCentroids().
//                double bcd = (b->position() - centroidOfCentroids()).length();
//                if (max_flock_radius < bcd) { max_flock_radius = bcd; }
//            }
//            shape::Sphere flock_sphere(centroidOfCentroids(), max_flock_radius);
//            double flock_volume = flock_sphere.volume();
//            double density = boids().size() / flock_volume; //boids per m³
//            double cubic_meter_per_boid = 1 / density;
//
//    //      std::vector<double> densities = {0, 0.0030, 0.0040, 0.0055, 0.0065};
//    //      std::vector<double> densities = {0, 0.0020, 0.0030, 0.0055, 0.0065};
//            //~~~~~ ~~~~~ ~~~~~ ~~~~~ ~~~~~ ~~~~~ ~~~~~ ~~~~~ ~~~~~ ~~~~~ ~~~~~ ~~~~
//            // TODO 20261123 revert to 20261118_ga_murm_sep_weighted_align
//    //      std::vector<double> densities = {0, 0.0030, 0.0040, 0.0055, 0.0065};
//            std::vector<double> densities = {0, 0.0020, 0.0030, 0.0055, 0.0065};
//            //~~~~~ ~~~~~ ~~~~~ ~~~~~ ~~~~~ ~~~~~ ~~~~~ ~~~~~ ~~~~~ ~~~~~ ~~~~~ ~~~~
//            std::vector<double> scores    = {0, 0,      1,      1,      0};
//            double score = parameterToWeightWithRamps(density, densities, scores);
//            if ((clock().frameCounter() % 100) == 99)
//            {
//                std::cout << "    " << clock().frameCounter();
//                std::cout << ": flock density = " << density;
//                std::cout << "  m³ per boid = " << cubic_meter_per_boid;
//                std::cout << "  score = " << score;
//                std::cout << std::endl;
//            }
//            total_density_score_ += score;
//        }
    
    
    //~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~
    // TODO 20261128 allow a bit lower density, more cleanup.
    
//        void recordPerStepDensityScore()
//        {
//            double max_flock_radius = 0;
//            for (auto b : boids())
//            {
//                // distance from boid to flock's centroidOfCentroids().
//                double bcd = (b->position() - centroidOfCentroids()).length();
//                if (max_flock_radius < bcd) { max_flock_radius = bcd; }
//            }
//            shape::Sphere flock_sphere(centroidOfCentroids(), max_flock_radius);
//            double flock_volume = flock_sphere.volume();
//            double density = boids().size() / flock_volume; //boids per m³
//            double cubic_meter_per_boid = 1 / density;
//            std::vector<double> densities = {0, 0.0020, 0.0030, 0.0055, 0.0065};
//            std::vector<double> scores    = {0, 0,      1,      1,      0};
//
//    //        debugPrint(density)
//
//            if (EF::predator_mode)
//            {
//                // QQQ oh, fewer boids, so the densities are much lower
//    //            double target_density = 0.0040;
//    //            double target_density = 0.0400;
//    //            double target_density = 0.0004;
//    //            double target_density = 0.0040;
//                double target_density = 0.0020;
//                densities =
//                {
//                    0,
//                    target_density * 0.6,
//                    target_density * 0.8,
//                    target_density * 1.2,
//                    target_density * 1.4
//                };
//            }
//    //        debugPrint(util::vec_to_string(densities))
//
//            double score = parameterToWeightWithRamps(density, densities, scores);
//
//    //        if ((clock().frameCounter() % 100) == 99)
//            if (clock().frameCounter() == 499)
//            {
//                std::cout << "    " << clock().frameCounter();
//                std::cout << ": flock density = " << density;
//                std::cout << "  m³ per boid = " << cubic_meter_per_boid;
//                std::cout << "  score = " << score;
//                std::cout << std::endl;
//            }
//
//    //        total_density_score_ += score;
//
//            total_density_score_ += (EF::predator_mode ?
//    //                                 util::remap_interval(score, 0, 1, 0.8, 1) :
//    //                                 util::remap_interval(score, 0, 1, 0.6, 1) :
//
//    //                                 util::remap_interval(score, 0, 1, 0.8, 1) :
//                                     //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~
//                                     // TODO 20261127 WIP on "isolated boid" for predator_mode
//
//    //                                 util::remap_interval(score, 0, 1, 0.7, 1) :
//                                     util::remap_interval(score, 0, 1, 0.5, 1) :
//                                     //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~
//
//                                     score);
//
//
//    //        debugPrint(score)
//    //        debugPrint(total_density_score_)
//
//        }

    
    void recordPerStepDensityScore()
    {
        double max_flock_radius = 0;
        for (auto b : boids())
        {
            // distance from boid to flock's centroidOfCentroids().
            double bcd = (b->position() - centroidOfCentroids()).length();
            if (max_flock_radius < bcd) { max_flock_radius = bcd; }
        }
        shape::Sphere flock_sphere(centroidOfCentroids(), max_flock_radius);
        double flock_volume = flock_sphere.volume();
        double density = boids().size() / flock_volume; //boids per m³
        double cubic_meter_per_boid = 1 / density;
        std::vector<double> densities = {0, 0.0020, 0.0030, 0.0055, 0.0065};
        std::vector<double> scores    = {0, 0,      1,      1,      0};

        if (EF::predator_mode)
        {
//            double target_density = 0.0020;
            //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
            // TODO 20261128 decrease exponent in isolationScore().
//            double target_density = 0.0010;
            double target_density = 0.0015;
            //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
            densities =
            {
                0,
                target_density * 0.6,
                target_density * 0.8,
                target_density * 1.2,
                target_density * 1.4
            };
        }

        double score = parameterToWeightWithRamps(density, densities, scores);
        
        // if ((clock().frameCounter() % 100) == 99)
        if (clock().frameCounter() == 499)
        {
            std::cout << "    " << clock().frameCounter();
            std::cout << ": flock density = " << density;
            std::cout << "  m³ per boid = " << cubic_meter_per_boid;
            std::cout << "  score = " << score;
            std::cout << std::endl;
        }

        // Score "strength" for predator_mode
//        double s = 0.3;
        //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
        // TODO 20261128 move strength between last two values: 0.3 and 0.5
//        double s = 0.5;
//        double s = 0.4;
        double s = 0.3;
        //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

        total_density_score_ += (EF::predator_mode ?
                                 
                                 //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~
                                 // TODO 20261127 WIP on "isolated boid" for predator_mode

//                                 util::remap_interval(score, 0, 1, 0.7, 1) :
//                                 util::remap_interval(score, 0, 1, 0.5, 1) :
                                 util::remap_interval(score, 0, 1, 1 - s, 1) :
                                 //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~

                                 score);
    }
    
    //~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~

    //~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~

    //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

    double densityScore() const
    {
        return total_density_score_ / max_simulation_steps();
    }

    
    //~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~

    // Needs refactoring, combines the (now) three objectives for murmuration.
    double centroidScore() const
    {
        // TODO XXX very temp
        double d = centroidDistanceScore();
        
        //~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~
        // TODO 20261107 try without "anti donut hole" score;
        // TODO 20261107 restore "anti donut hole" score, but less strict
//        double a = centroidAntiDonutScore();
//        double a = 1;
//        double a = centroidAntiDonutScore();
        //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
        // TODO 20261112 bring back anti-donut
//        double a = 1;
        double a = centroidAntiDonutScore();
        //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
        //~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~
        
        //~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~
        // TODO 20261008 try turning off manifold for per_boid_centroid_mode
//        double m = centroidManifoldScore();
        //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
        // TODO 20261109 try bringing back manifold
//        double m = EF::per_boid_centroid_mode ? 1 : centroidManifoldScore();
        
        //~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~
        // TODO 20261113 turn off manifold, allow slightly lower density
        
//        double m = centroidManifoldScore();
        double m = 1;

        //~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~ ~~~~

        //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
        //~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~
        
        //~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~
        // TODO 20261102 wip flock density score.

        double n = densityScore();

//        double hypervolume = d * a * m;
        double hypervolume = d * a * m * n;

        //~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~

        {
            std::cout << "        " << hypervolume;
            std::cout << " (centroidDistanceScore()=" << d;
            std::cout << "  centroidAntiDonutScore()=" << a;
            //~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~
            // TODO 20261102 wip flock density score.

//            std::cout << "  centroidManifoldScore()=" << m << ")" << std::endl;
            std::cout << "  centroidManifoldScore()=" << m;
            std::cout << "  densityScore=" << n << ")" << std::endl;

            //~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~
        }
        return hypervolume;
    }
  
    // Returns "murmurations manifold score" after run completes.
    double centroidManifoldScore() const
    {
        return sum_of_boid_manifold_score_ / boidStepPerSim();
    }

    // Average speed for each Boid on each simulation step.
    double centroidDistanceScore() const
    {
        return sum_of_centroid_distance_score_ / boidStepPerSim();
    }

    //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
    // TODO 20261011 replace Flock::centroid() with Flock::centroidOfCentroids()

//        double perBoidCentroidDistanceScore(Boid* boid) const
//        {
//            double distance = (boid->position() - centroid()).length();
//            double max = centroidMaxDistance();
//    //        return util::remap_interval_clip(distance, max * 0.3, max, 1, 0.3);
//            return (distance < max) ? 1 : 0;
//        }

    //~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~
    // TODO 20261015 blend per_boid_centroid with centroidOfCentroids()

//        double perBoidCentroidDistanceScore(Boid* boid) const
//        {
//    //        double distance = (boid->position() - centroid()).length();
//            double distance = (boid->position() - boid->centroid()).length();
//            double max = centroidMaxDistance();
//            return (distance < max) ? 1 : 0;
//        }

    
    //~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~
    // TODO 20261016 change centroid weighting from 0.3 to 0.7
    
//        double perBoidCentroidDistanceScore(Boid* boid) const
//        {
//    //        double distance = (boid->position() - boid->centroid()).length();
//            Vec3 center = util::interpolate(0.3,
//                                            boid->centroid(),
//                                            centroidOfCentroids());
//            double distance = (boid->position() - center).length();
//    //        double max = centroidMaxDistance();
//    //        return (distance < max) ? 1 : 0;
//            return (distance < centroidMaxDistance()) ? 1 : 0;
//        }

    
    //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
    // TODO 20261017 tweaks to centroid_blend and max_dist scale.

//        double perBoidCentroidDistanceScore(Boid* boid) const
//        {
//
//
//
//
//
//    //        Vec3 center = util::interpolate(0.3,
//            Vec3 center = util::interpolate(0.7,
//                                            boid->centroid(),
//                                            centroidOfCentroids());
//
//            //~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~
//            // TODO 20261016 change centroid weighting from 0.3 to 0.7
//
//            if (boid == selectedBoid())
//            {
//                Vec3 bp = boid->position();
//                draw().addAnnotationLine(bp, center, Color::cyan(), 0.05);
//                draw().addAnnotationLine(bp, centroidOfCentroids(), Color::blue(), 0.05);
//            }
//            //~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~
//
//
//            double distance = (boid->position() - center).length();
//            return (distance < centroidMaxDistance()) ? 1 : 0;
//        }

    
    //~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~
    // TODO 20261115 add FP::murmCentroidBlend()

//        double perBoidCentroidDistanceScore(Boid* boid) const
//        {
//    //    //        Vec3 center = util::interpolate(0.3,
//    //            Vec3 center = util::interpolate(0.7,
//    //                                            boid->centroid(),
//    //                                            centroidOfCentroids());
//
//            // TODO 20261017 should be subject evolutionary optimization.
//    //        double centroid_blend = 0.3;
//    //        double centroid_blend = 0.7;
//            double centroid_blend = 0.6;
//            Vec3 center = util::interpolate(centroid_blend,
//                                            boid->centroid(),
//                                            centroidOfCentroids());
//
//            //~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~
//            // TODO 20261016 change centroid weighting from 0.3 to 0.7
//
//            if (boid == selectedBoid())
//            {
//                Vec3 bp = boid->position();
//                draw().addAnnotationLine(bp, center, Color::cyan(), 0.05);
//                draw().addAnnotationLine(bp, centroidOfCentroids(), Color::blue(), 0.05);
//            }
//            //~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~
//
//
//            double distance = (boid->position() - center).length();
//            return (distance < centroidMaxDistance()) ? 1 : 0;
//        }
    
    double perBoidCentroidDistanceScore(Boid* boid) const
    {
//        // TODO 20261017 should be subject evolutionary optimization.
//        double centroid_blend = 0.6;
//        Vec3 center = util::interpolate(centroid_blend,
//                                        boid->centroid(),
//                                        centroidOfCentroids());
        
        // Blend between flock centroid and per-boid estimated centroid.
        Vec3 center = util::interpolate(fp().murmCentroidBlend(),
                                        boid->centroid(),
                                        centroidOfCentroids());

        //~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~
        // TODO 20261016 change centroid weighting from 0.3 to 0.7
//        if (boid == selectedBoid())
        
        if ((boid == selectedBoid()) and
            EF::murmuration_mode and
            EF::per_boid_centroid_mode)

        {
//            Vec3 bp = boid->position();
//            draw().addAnnotationLine(bp, center, Color::cyan(), 0.05);
//            draw().addAnnotationLine(bp, centroidOfCentroids(), Color::blue(), 0.05);
//            draw().addAnnotationLine(bp, boid->centroid(), Color::black(), 0.05);
            boid->annotationLineToPoint(center, Color::cyan(), 0.05);
            boid->annotationLineToPoint(centroidOfCentroids(), Color::blue(), 0.05);
            boid->annotationLineToPoint(boid->centroid(), Color::black(), 0.05);
        }
        //~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~
        
        double distance = (boid->position() - center).length();
        return (distance < centroidMaxDistance()) ? 1 : 0;
    }

    //~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~

    //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

    //~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~

    //~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~   ~~

    //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~

    double centroidAntiDonutScore() const
    {
        return total_anti_donut_good_steps_ / fp().maxSimulationSteps();
    }

    
    //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
    // TODO 20250709 only called in printRunStats() replace with speedScore()?
    
    // Average speed for each Boid on each simulation step.
    double averageSpeedPerBoidStep() const
    {
        return sum_of_speeds_over_all_boid_steps_ / boidStepPerSim();
    }
    //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

    // Average speed for each Boid on each simulation step.
    double speedScore() const
    {
        return sum_of_speed_scores_over_all_boid_steps_ / boidStepPerSim();
    }

    //~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~
    // TODO 20261120 bring back curvature objective to REDUCE it.

//    // Compute average curvature per boid step, then remap for scoring.
//    double curvatureScore() const
//    {
//        double average_curvature = sum_curvature_ / boidStepPerSim();
//        double max_penalty = EF::murmuration_mode ? 0.1 : 0.2;
//        return util::remap_interval_clip(average_curvature,
//                                         0, 0.1,
//                                         1 - max_penalty, 1);
//    }
  
    // Compute average curvature per boid step, then remap for scoring.
    double curvatureScore() const
    {
        double score = 0;
        double average_curvature = sum_curvature_ / boidStepPerSim();
        double max_penalty = 0.2;
        if (EF::murmuration_mode)
        {
            //~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~
            // TODO 20261120 oops that version was always either 0.8 or 1.0
//            double max_curvature = 0.5;  // 0.075 in previous too-curvy version
//            score = average_curvature < max_curvature ? 1 : 1 - max_penalty;

            score =  util::remap_interval_clip(average_curvature,
                                               0.05, 0.09,
                                               1, 1 - max_penalty);

            //~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~
        }
        else
        {
            score =  util::remap_interval_clip(average_curvature,
                                               0, 0.1,
                                               1 - max_penalty, 1);
        }
        return score;
    }

    //~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~

    // Accumulators for alignment score.
    // TODO Relocate in file?
    double sum_of_alignment_scores_over_all_boid_steps_ = 0;

    //~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~
    // TODO 20260712 refactor nearest neighbors cache

//    // Called each simulation step, record alignment score. Sums pos dot product.
//    void recordAlignmentScorePerStep()
//    {
//        for (auto b : boids())
//        {
//            double sum_pos_aligns = 0;
//            for (Boid* n : b->nearest_neighbors())
//            {
//                double d = Vec3::dot(b->forward(), n->forward());
//                if (d > 0) { sum_pos_aligns += d; }
//            }
//            sum_pos_aligns /= b->nearest_neighbors().size();  // ave pos align
//            sum_of_alignment_scores_over_all_boid_steps_ += sum_pos_aligns;
//        }
//    }

    // Called each simulation step, record alignment score. Sums pos dot product.
    void recordAlignmentScorePerStep()
    {
        for (auto b : boids())
        {
            double sum_pos_aligns = 0;
            for (Boid* n : b->nearestNeighbors())
            {
                double d = Vec3::dot(b->forward(), n->forward());
                if (d > 0) { sum_pos_aligns += d; }
            }
            sum_pos_aligns /= b->nearestNeighbors().size();  // ave pos align
            sum_of_alignment_scores_over_all_boid_steps_ += sum_pos_aligns;
        }
    }

    //~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~
\
    // Average alignment for each Boid with 7 neighbors on each simulation step.
    double alignmentScore() const
    {
        return (sum_of_alignment_scores_over_all_boid_steps_ /
                boidStepPerSim());
    }

    // Accumulators for cluster score.
    // TODO Relocate in file?
    double sum_of_cluster_counts_over_all_sim_steps_ = 0;

    // Called once per simulation step.
    void recordClusterScorePerStep()
    {
        double max_cluster_count = 6;  // Perfect score for 6 or more clusters.
        double cc = countClusters();
        double cc_score = std::pow(util::clip01(cc / max_cluster_count), 0.3);
        sum_of_cluster_counts_over_all_sim_steps_ += cc_score;
    }
    
    // Average alignment for each Boid with 7 neighbors on each simulation step.
    double clusterScore() const
    {
        return (sum_of_cluster_counts_over_all_sim_steps_ /
                fp().maxSimulationSteps());
    }
    
    // Count the number of boid clusters using a version of DBSCAN algorithm.
    int countClusters() const
    {
        // Clustering parameters.
        //        int dbscan_min_points = 4;
        //        double dbscan_epsilon = 5;
        int dbscan_min_points = 5;
        double dbscan_epsilon = 8;
        // Copy Boid positions into a vector of DBSCAN::Point.
        size_t boid_count = boids().size();
        std::vector<DBSCAN::Point> points(boid_count);
        for (int i = 0; i < boid_count; i++)
        {
            const Vec3& bp = boids()[i]->position();
            points[i].x = bp.x();
            points[i].y = bp.y();
            points[i].z = bp.z();
        }
        // Run DBSCAN clustering algorithm.
        DBSCAN dbscan(dbscan_min_points, dbscan_epsilon, points);
        // Return number of clusters found.
        return dbscan.getClusterCount();
    }

    // Test all Boids against each Obstacle. Enforce constraint if necessary by
    // moving Boid to the not-ExcludedFrom side of Obstacle surface.
    void enforceObsBoidConstraints()
    {
        for_all_boids([&](Boid* b){ b->enforceObstacleConstraint(); });
    }
    
    // Like enforceObsBoidConstraints() but preserves boid's speed and obstacle
    // collision count. Used after initBoidPose() or after obstacle set change.
    void enforceObsBoidConstraintsDoNotCount()
    {
        auto enforce_one_boid_do_not_count = [&](Boid* b)
        {
            double speed = b->speed();
            int count = b->getObsCollisionCount();
            b->enforceObstacleConstraint();
            b->setObsCollisionCount(count);
            b->setSpeed(speed);
        };
        for_all_boids(enforce_one_boid_do_not_count);
    }
    
    
    //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
    // TODO 20261127 WIP on "isolated boid" for predator_mode
    
    // TODO I was also thinking about a neighborhood density metric:
    //      find a bounding sphere for the 7 neighbors and return its density.

    double total_isolated_score_ = 0;

    void recordIsolationScorePerStep()
    {
        //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
        // TODO 20261128 decrease isolation_threshold from 10 to 5.
//        double isolation_threshold = 10;  // QQQ raw inline constant !!!
        double isolation_threshold = 5;  // QQQ raw inline constant !!!
        //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
        for (auto boid : boids())
        {
            Vec3 nnp = boid->nearestNeighbor().position();
            double nnd = (boid->position() - nnp).length();
            if (nnd > isolation_threshold) { total_isolated_score_++; }
            if (nnd > isolation_threshold)
            {
                draw().addAnnotationLine(nnp, boid->position(), Color(0.5));
            }
        }
    }
    
//    double isolationScore() const
//    {
//        return 1 - (total_isolated_score_ / boidStepPerSim());
//    }
    
    double isolationScore() const
    {
        double fraction_bad = total_isolated_score_ / boidStepPerSim();
        double fraction_good = 1 - fraction_bad;
        //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
        // TODO 20261128 decrease exponent in isolationScore().
        
//        return std::pow(fraction_good, 10);

//        double exponent = 10;
        double exponent = 5;
        return std::pow(fraction_good, exponent);

        //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
    }

    //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~

    
    //~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~
    // TODO 20261130 WIP on new "local_centroid" for predator_mode.
    
    //~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~
    // TODO 20261201 more WIP on "local_centroid" for predator_mode.

//    void recordLocalCentroidScorePerStep()
//    {
//        std::cout << "recordLocalCentroidScorePerStep()" << std::endl;
//    }
  
    // Sum up weighted scores for every boid-step.
    double sum_of_local_centroid_score_ = 0;

    
    void recordLocalCentroidScorePerStep()
    {
        // Update the per-boid estimated centroid.
        for (auto b : boids()) {b->updateEstimatedCentroid();}

        Vec3 sum_of_boid_positions;
        for (auto b : boids()) { sum_of_boid_positions += b->position(); }
        centroid_of_centroids_ = sum_of_boid_positions / boids().size();
        
        for (auto b : boids())
        {
            sum_of_local_centroid_score_ += perBoidCentroidDistanceScore(b);
        }
    }

    double localCentroidScore() const
    {
        return sum_of_local_centroid_score_ / boidStepPerSim();
    }
    
    //~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~

    //~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~

        
    //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
    // TODO 20260905 try using more threads when using 10x pop for murmuration

//    // Apply the given function to all Boids using two parallel threads.
//    //
//    // (At first this spun up N(=3) new threads to run in parallel. But that
//    //  provided almost no benefit. Probably the savings being canceled out by
//    //  thread launching overhead. Now creates ONE thread and splits the load
//    //  between it and this main thread. On 20240527 I tried adjusting the load
//    //  ratio between the threads. (Used util::Timer and averaged over all calls
//    //  in an evolution run.) I got maybe 1-2% improvement but didn't think it
//    //  was worth the extra code complexity. Verified that two threads are
//    //  better than one.)
//    //
//    void for_all_boids(std::function<void(Boid* b)> boid_func)
//    {
//        // Apply "boid_func" to boids between indices "first" and "last"
//        auto chunk_func = [&](int first, int last)
//        {
//            int end = std::min(last, int(boids().size()));
//            for (int i = first; i < end; i++) { boid_func(boids().at(i)); }
//        };
//        int boid_count = int(boids().size());
//        int boids_per_thread = 1 + (boid_count * 0.5);
//        if (EF::enable_multithreading)
//        {
//            std::thread helper(chunk_func, 0, boids_per_thread);
//            chunk_func(boids_per_thread, boid_count);
//            helper.join();
//        }
//        else
//        {
//            chunk_func(0, boid_count);
//        }
//    };


    // Apply the given function to all Boids using two parallel threads.
    //
    // (At first this spun up N(=3) new threads to run in parallel. But that
    //  provided almost no benefit. Probably the savings being canceled out by
    //  thread launching overhead. Now creates ONE thread and splits the load
    //  between it and this main thread. On 20240527 I tried adjusting the load
    //  ratio between the threads. (Used util::Timer and averaged over all calls
    //  in an evolution run.) I got maybe 1-2% improvement but didn't think it
    //  was worth the extra code complexity. Verified that two threads are
    //  better than one.)
    //
    void for_all_boids(std::function<void(Boid* b)> boid_func)
    {
        // Apply "boid_func" to boids between indices "first" and "last"
        auto chunk_func = [&](int first, int last)
        {
            int end = std::min(last, int(boids().size()));
            for (int i = first; i < end; i++) { boid_func(boids().at(i)); }
        };
        
//        int boid_count = int(boids().size());
//        int boids_per_thread = 1 + (boid_count * 0.5);

        //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
        // TODO 20260910 try changing target_boids_per_thread from 100 to 200
//        double target_boids_per_thread = 100;
        double target_boids_per_thread = 200;
        //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
        double boid_count = boids().size();
        int thread_count = boid_count / target_boids_per_thread;
        
//        debugPrint(target_boids_per_thread);
//        debugPrint(boid_count);
//        debugPrint(thread_count);
//        assert(thread_count > 0);
        
        int boids_per_thread = 1 + (boid_count / thread_count);
        
        if (EF::enable_multithreading)
//        {
//            std::thread helper(chunk_func, 0, boids_per_thread);
//            chunk_func(boids_per_thread, boid_count);
//            helper.join();
//        }
        
        {
            int chunk_start_index = 0;
            int chunk_end_index = boids_per_thread;

            // Do each chunk in a parallel thread.
            std::vector<std::thread> threads;
            
            //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
            // TODO 20260910 try changing target_boids_per_thread from 100 to 200

//            for (int r = 0; r < thread_count; r++)
//            {
//                threads.push_back(std::thread(chunk_func,
//                                              chunk_start_index,
//                                              chunk_end_index));
//                chunk_start_index = chunk_end_index;
//                chunk_end_index += boids_per_thread;
//            }

            // Start thread_count-1 helper threads
            for (int r = 0; r < (thread_count - 1); r++)
            {
                threads.push_back(std::thread(chunk_func,
                                              chunk_start_index,
                                              chunk_end_index));
                chunk_start_index = chunk_end_index;
                chunk_end_index += boids_per_thread;
            }
            
            // Compute the final chunk "here" in the original thread
            chunk_func(chunk_start_index, chunk_end_index);

            //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~

            // Wait for helper threads to finish, join them with this thread.
            for (auto& t : threads) { t.join(); }
        }

        
        else
        {
            chunk_func(0, boid_count);
        }
    };

    //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

    std::string log_prefix;

    // Keep track of a smoothed (LPF) version of frames per second metric.
    void update_fps()
    {
        double fd = clock().frameDuration();
        fps_.blend((fixed_time_step() ? fixed_fps() : int(1 / fd)), 0.95);
    }
    
    // Returns pointer to the currently selected boid, the one that the tracking
    // camera tracks, for which steering force annotation is shown.
    Boid* selectedBoid() { return boids().at(selected_boid_index_); }
    const Boid* selectedBoid() const { return boids().at(selected_boid_index_); }

    // Check if selected boid needs to be changed in response to "S" cmd in UI.
    void updateSelectedBoidForGUI()
    {
        int s = draw().selectedBoidIndex() % boids().size();
        if (s != selected_boid_index_) { selected_boid_index_ = s; }
        Boid::setSelected(boids().at(selected_boid_index_));
    }
    
    void setSelectedBoid(int index_into_boids)
    {
        assert(index_into_boids >= 0 and index_into_boids < boids().size());
        
        selected_boid_index_ = index_into_boids;
        draw().selectedBoidIndex() = index_into_boids;
        Boid::setSelected(boids().at(index_into_boids));
    }
    
    void setSelectedBoid(Boid* boid)
    {
        // TODO probably could be done with std::find?
        for (int i = 0; i < boids().size(); i++)
        {
            if (boids()[i] == boid) { setSelectedBoid(i); }
        }
    }
    
    // Find index into obstacleSets() (obstacle_sets_) for a given string name.
    int obstacleSetsNameToIndex(const std::string& name)
    {
        int index = -1;
        auto os = obstacleSets();
        // TODO probably should use std::find()?
        for (int i = 0; i < os.size(); i++)
        {
            if (name == os.at(i).name()) { index = i; }
        }
        bool obstacle_set_name_found = index >= 0;
        if (not obstacle_set_name_found)
        {
            std::cout << "Obstacle set name: " << name;
            std::cout << " is not one of:" << std::endl;
            for (int i = 0; i < os.size(); i++)
            {
                std::cout << os.at(i).name() << std::endl;
            }
        }
        assert(obstacle_set_name_found);
        return index;
    }

    // Create and cache a collection of ObstacleSet objects. One is designated
    // the default initial set, via static FlockParameters. The user can cycle
    // through the sets during simulation using the "O" (obstacle set) command.
    const std::vector<ObstacleSet>& obstacleSets()
    {
        if (obstacle_sets_.empty())
        {
            auto iside = Obstacle::inside;
            auto oside = Obstacle::outside;
            Vec3 sc = FlockParameters().sphereCenter();
            double sr = FlockParameters().sphereRadius();
            
            Obstacle* big_sphere = new SphereObstacle(sr, sc, oside);
            Obstacle* little_sphere = new SphereObstacle(sr / 4, sc, iside);
            Obstacle* right_cyl = new CylinderObstacle(sr * 0.2,
                                                       sc + Vec3(sr*0.6,  sr, 0),
                                                       sc + Vec3(sr*0.6, -sr, 0),
                                                       iside);
            Obstacle* plane = new PlaneObstacle(Vec3(0,1,0), sc, sr, sr * 0.001);
            
            // Set 0: just the big sphere.
            obstacle_sets_.push_back(ObstacleSet("BigSphere",
                                                 {big_sphere}));
            
            // Set 1: one sphere inside another
            obstacle_sets_.push_back(ObstacleSet("BigAndSmallSphere",
                                                 {big_sphere, little_sphere}));
            
            // Set 2: sphere and right hand vertical cylinder.
            obstacle_sets_.push_back(ObstacleSet("BigSphereRightCyl",
                                                 {big_sphere, right_cyl}));
            
            // Set 3: sphere and 6 cylinders parallel to main axes.
            {
                ObstaclePtrList obs;
                obs.push_back(big_sphere);
                double c6r = sr *  4 / 30;
                double c6o = sr * 15 / 30;
                double c6h = 50;
                auto add_3_cyl = [&](double c6o)
                {
                    auto add_cyl = [&](double r, Vec3 t, Vec3 b)
                    { obs.push_back(new CylinderObstacle(r, t, b, iside)); };
                    add_cyl(c6r, Vec3(-c6h, 0, c6o), Vec3(c6h, 0, c6o));
                    add_cyl(c6r, Vec3(c6o, -c6h, 0), Vec3(c6o, c6h, 0));
                    add_cyl(c6r, Vec3(0, c6o, -c6h), Vec3(0, c6o, c6h));
                };
                add_3_cyl(c6o);
                add_3_cyl(-c6o);
                obstacle_sets_.push_back(ObstacleSet("Sphere_and_6_Cyl", obs));
            }
            
            // Set 4: big sphere and horizontal plane.
            obstacle_sets_.push_back(ObstacleSet("BigSpherePlane",
                                                 {big_sphere, plane}));
            
            // Set 5: 35 random spheres inside big sphere.
            {
                int count = 35;
                ObstaclePtrList obs;
                obs.push_back(big_sphere);
                std::vector<double> radii;
                for (int i = 0; i < count; i++)
                {
                    radii.push_back(EF::RS().random2(4, 10));
                }
                double m = 4;  // margin between spheres.
                int t = 4000;  // max retries.
                auto centers = shape::arrangeNonOverlappingSpheres(radii, m, sr, t);
                for (int i = 0; i < count; i++)
                {
                    obs.push_back(new SphereObstacle(radii[i], centers[i], iside));
                }
                obstacle_sets_.push_back(ObstacleSet("SmallSpheresInBigSphere",
                                                     obs));
            }

            // Set n: single BoxObstacle containment.
            {
                double s = 41;
                debugPrint(s);
                s *= std::pow(200.0 / 1400.0, 1.0 / 3.0);
                //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
                // TODO 20260808 random test
                s = 60;
                //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
                debugPrint(s);
                Obstacle* bo = new BoxObstacle({}, s * 2, s, s * 2, oside);
                obstacle_sets_.push_back(ObstacleSet("BoxObstacle", {bo}));
            }

            // Set 6: no obstacles.
            obstacle_sets_.push_back(ObstacleSet("NoObstacles", {}));
            
            util::VerifyUniqueNames vun("obstacle set");
            for (const auto& os : obstacle_sets_) { vun.verify(os.name()); }
        }
        return obstacle_sets_;
    }
    
    // Index (into obstacleSets()) of the currently selected ObstacleSet.
    // -1 indicates initialization is required.
    static inline int selected_obstacle_set_index_ = -1;

    // Check to see if the selected ObstacleSet has changed, say by the user
    // typing the "O" command. If so, propagate change to all boids in flock.
    void useObstacleSet() { useObstacleSet(selected_obstacle_set_index_); }
    void useObstacleSet(int n)
    {
        if (n != selected_obstacle_set_index_)
        {
            // Change ObstacleSet selection on Flock
            obstacles() = obstacleSets().at(n).obstacles();
            // Propagate ObstacleSet selection to all boids in Flock
            setObstaclesOnAllBoids();
            // Clear previous static scene elements.
            draw().clearStaticScene();
            // Update cycle counters.
            selected_obstacle_set_index_ = n;
            draw().obstacleSetIndex() = n;
            // Add new obstacles to static scene.
            for (auto& o : obstacles()) { o->addToScene(); }
        }
    }

    // For each boid in flock: set its obstacle set to be the obstacle set
    // currently selected for this flock.
    void setObstaclesOnAllBoids()
    {
        for_all_boids([&](Boid* b){ b->set_flock_obstacles(&obstacles()); });
    }

private:
    // TODO relocate these to be with other private members.
    static inline std::mutex iss_mutex;
    static inline bool static_scene_initialized = false;
public:
  
    // Initialize static scene for Draw, based on named ObstacleSet.
    // Called from Flock constructor, executed only once, thread safe via mutex.
    void initializeStaticScene() {initializeStaticScene(fp().useObstacleSet());}
    void initializeStaticScene(const std::string& os_name)
    {
        std::lock_guard<std::mutex> issm(iss_mutex);
        if (not static_scene_initialized)
        {
            auto& draw = Draw::getInstance();
            bool enable = draw.enable();
            draw.setEnable(true);
            int os_index = obstacleSetsNameToIndex(os_name);
            useObstacleSet(os_index);
            draw.setEnable(enable);
            static_scene_initialized = true;
        }
    }

    // Check if obstacle set needs to be changed in response to "O" cmd in UI.
    void updateObstacleSetForGUI()
    {
        int osi = draw().obstacleSetIndex() % obstacleSets().size();
        if (osi != selected_obstacle_set_index_)
        {
            useObstacleSet(osi);
            enforceObsBoidConstraintsDoNotCount();
        }
    }
    
    // Simulation continues running until this returns false.
    bool still_running()
    {
        bool a = (not draw().enable()) ? true : not draw().exitFromRun();
        bool b = clock().frameCounter() < max_simulation_steps();
        return a and b;
    }
    
    static void unit_test()
    {
        Flock f;
    }
};

//------------------------------------------------------------------------------
//
//  EvoFlock.h -- new flock experiments
//
//  Top level header file for evoflock project
//
//  Main entry points:
//    EF::runOneFlockEvolution()
//    EF::runFlockEvolutionLoop()
//    EF::setUsingGP()
//    EF::setUsingGA()
//    EF::usingGP()
//    EF::usingGA()
//    EF::RS()
//
//  Created by Craig Reynolds on September 3, 2024.
//  MIT License -- Copyright © 2024 Craig Reynolds
//------------------------------------------------------------------------------

#pragma once
#include <string>
#include <fstream>

// Working around a semi-circular definition chain: include Utilities.h for the
// RandomSequence class, which is used globally within EvoFlock.
#include "Utilities.h"


// Then define accessors for EvoFlock's random number generator: EF::RS().
// Also define a handful of global EvoFlock state variables.
namespace EvoFlock
{

// No evo. Replay previous results in visualizePreviouslyLoggedFlockParameters.
inline static bool visualize_previous_results_mode = false;
//inline static bool visualize_previous_results_mode = true;


// Accessors for global RS (RandomSequence) for all of EvoFlock
inline static RandomSequence rs_default_;
inline static RandomSequence* rs_ = &rs_default_;
inline void setRS(RandomSequence& rs) { rs_ = &rs; }
inline RandomSequence& RS(){ return *rs_; }

// Global switch to enable/disable multithreading.
inline static bool enable_multithreading = true;

// Controls roll (rotation around forward axis) blend rate for Boid and Camera.
inline static double roll_rate = 0.99;

// Select which objectives to enable.
inline static bool use_avoid_objective     = true;
inline static bool use_separate_objective  = true;
inline static bool use_speed_objective     = true;
inline static bool use_curvature_objective = true;
inline static bool use_alignment_objective = true;
inline static bool use_cluster_objective   = true;
inline static bool use_centroid_objective  = true;

//~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~
// TODO 20261125 new, more formal, density objective for predator_mode
//               replaces the very ad hoc one used in predator_mode.
inline static bool use_density_objective  = true;

//~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~

//~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
// TODO 20261127 WIP on "isolated boid" for predator_mode
inline static bool use_isolation_objective  = true;
//~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~

//~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~
// TODO 20261130 WIP on new "local_centroid" for predator_mode.
inline static bool use_local_centroid_objective  = true;
//~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~

inline static bool use_anti_donut_objective  = true;

inline static bool use_manifold_objective = true;

//~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~
// TODO 20260428 move temp murmuration parameters to EF
double center_max_dist = 40;
double center_min_dist = center_max_dist * 0.4;
double centering_strength = 90;
//~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~

// experimental / temp?
inline static int override_boids_per_flock = -1;

//~    ~    ~    ~    ~    ~    ~    ~    ~    ~    ~    ~    ~    ~    ~    ~
// TODO 20260713 skipThink only for visualization


//~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
// TODO 20261221 Try reviving this

//~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~
// TODO 20261224 skip think refactor -- remove override_skip_think
// experimental / temp?
//inline static int override_skip_think = -1;
//~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~

//~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
// TODO 20261223 skip think refactor


// Controls skipping of "think" (steering compute) cycles for boids. If -1 then
// think every sim step. If > 0 then think only once per skip_think sim steps.
// (Would it be clearer if 0 meant never skip?)
int skip_think = -1;

//~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~


//~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~

//~    ~    ~    ~    ~    ~    ~    ~    ~    ~    ~    ~    ~    ~    ~    ~


//~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
// TODO 20260827 revert back to "basic flocking" for regression testing

//~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~
// TODO 20261124 revert back to "basic flocking" for regression testing

// Special mode for simulating murmurations.
//inline static bool murmuration_mode = false;
//inline static bool murmuration_mode = true;
inline static bool murmuration_mode = false;

//~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~  ~~

//~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~


//~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
// TODO 20261124 WIP EF::predator_mode

// Special mode for flocking based on predator avoidance.
inline static bool predator_mode = true;

//~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~


//~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
// TODO 20261005 experimenting with per-boid-centroid

inline static bool per_boid_centroid_mode = true;

//~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~


// Added for debugging BoxObstacle, maybe remove later?
inline static bool current_boid_is_selected = true;

// Global default target speed. Move to const section of FlockParameters?
inline static double default_target_speed = 20;

static inline bool using_GA_ = true;
inline bool usingGP() { return not using_GA_; }
inline bool usingGA() { return using_GA_; }
inline void setUsingGP() { using_GA_ = false; }
inline void setUsingGA() { using_GA_ = true; }

}  // end of namespace EvoFlock
namespace EF = EvoFlock;


// Include all the other EvoFlock headers.
#include "Agent.h"
#include "Boid.h"
#include "dbscan.h"
#include "Draw.h"
#include "flock.h"
#include "FlockParameters.h"
#include "GP.h"
#include "LazyPredator/LazyPredator.h"  // version 2.0 currently in subdirectory
#include "LocalSpace.h"
#include "obstacle.h"
#include "shape.h"
#include "Vec3.h"

// Define several top-level utilities used in various EvoFlock applications.
namespace EvoFlock
{

// Forward references
void visualizeBestIfRequested(LP::Population* population);
void visualizePreviouslyLoggedFlockParameters(const LP::FunctionSet& fs);
void injectHandWrittenCodeIntoPopulation(LP::FunctionSet& fs, LP::Population* p);

//~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
// TODO 20260831 temp code to record data in SimsPerFit1vs4.csv

// This had been in EvoFlock.h, was called in at the end of the block beginning
// “util::Timer t("Run evolution.");” inside EF::runOneFlockEvolution()

void recordDataForSimsPerFit1vs4(LP::Population* population, double time_in_sec)
{
    std::string pathname = "/Users/cwr/Desktop/SimsPerFit1vs4.csv";
    if (not fs::exists(pathname))
    {
        std::ofstream stream(pathname);
        stream << "date and time,best fit,runtime hours" << std::endl;
        stream.close();
    }
    std::ofstream stream(pathname, std::ios_base::app);
    stream << util::date_hours_minutes() << ",";
    stream << population->bestFitness()->getFitness() << ",";
    stream << time_in_sec / (60 * 60) << std::endl;  // convert seconds to hours
}

//~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~

// Check compatibility of evolvable parameter set, between FlockParameters, and
// the parameter set formed on the GP side in GpFunc "RunFlock".
void checkCompatibilityFpVsGpFunc()
{
    FlockParameters fp;
    const LP::FunctionSet& fs = GP::evoflockGaFunctionSet();
    const LP::GpFunction* gp_func = fs.lookupGpFunctionByName("RunFlock");
    
    std::cout << std::endl;
    gp_func->print();
    
    std::cout << std::endl;
    GP::evoflockGpFunctionSet().print();
    
    std::cout << std::endl;
    util::assertEqualTwoVecOfStrings(fp.allParameterNames(),
                                     gp_func->parameterNames(),
                                     "GpFunc RunFlock:",
                                     "FlockParameters:");
}

//~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~
// TODO 20261125 new, more formal, density objective for predator_mode

// Formalize the ad hoc nature of "major modes". Originally EF was built to
// optimize parameters for "classic boids". Then I added murmuration_mode to
// control optional behavior for modeling murmurations. On Nov 24 2026 I pivoted
// to experimenting with predator_mode for murmurations. This function asserts
// that those or future mode switches are mutually consistent.
void assertConsistentMajorModes()
{
    assert(not (murmuration_mode and predator_mode));
}

//~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~

void runOneFlockEvolution()
{
    // Does this run use GA (genetic algorithm) or GP (genetic programming)?
    EF::setUsingGA();
    // EF::setUsingGP();
    std::cout << "Evolution mode: " << (EF::usingGP()?"GP":"GA") << std::endl;
    
    //~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~
    // TODO 20261125 new, more formal, density objective for predator_mode

    assertConsistentMajorModes();
    
    // Select which objectives to enable, based on other mode flags.
    if (murmuration_mode)
    {
        use_avoid_objective     = true;
        use_separate_objective  = true;
        use_speed_objective     = true;
        use_curvature_objective = false;
        use_alignment_objective = false;
        use_cluster_objective   = false;
        use_centroid_objective  = true;
        use_density_objective   = false;
        use_isolation_objective = false;
        use_local_centroid_objective = false;
        use_anti_donut_objective= false;
        use_manifold_objective  = false;
    }
    else if (predator_mode)
    {
        use_avoid_objective     = true;
        use_separate_objective  = true;
        use_speed_objective     = true;
        //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
        // TODO 20261218 try again to limit average path curaature.
//        use_curvature_objective = false;
        use_curvature_objective = true;
        //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
        use_alignment_objective = false;
        use_cluster_objective   = false;
        use_centroid_objective  = false;
        use_density_objective   = true;
        use_isolation_objective = true;
        use_local_centroid_objective = true;
        use_anti_donut_objective = true;
        use_manifold_objective   = true;
    }
    else
    {
        use_avoid_objective     = true;
        use_separate_objective  = true;
        use_speed_objective     = true;
        use_curvature_objective = false;
        use_alignment_objective = false;
        use_cluster_objective   = false;
        use_centroid_objective  = false;
        use_density_objective   = false;
        use_isolation_objective = false;
        use_local_centroid_objective = false;
        use_anti_donut_objective= false;
        use_manifold_objective  = false;
    }

    debugPrint(murmuration_mode);
    debugPrint(use_avoid_objective);
    debugPrint(use_separate_objective);
    debugPrint(use_speed_objective);
    debugPrint(use_curvature_objective);
    debugPrint(use_alignment_objective);
    debugPrint(use_cluster_objective);
    debugPrint(use_centroid_objective);
    debugPrint(use_density_objective);

    //~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~

    checkCompatibilityFpVsGpFunc();  // Second call if unit tests not run.

    // Set likelihood of crossover versus hoist (on a randomly selected parent).
    LP::GpTree::likelihood_of_crossover_ = EF::usingGP() ? 0.9 : 1.0;
    debugPrint(LP::GpTree::likelihood_of_crossover_);

    // Enable multiprocessing (run 4 Flock simulations in parallel, process
    // Flock's boids in parallel).
    // enable_multithreading = false;
    enable_multithreading = true;

    std::cout << "Use multithreading: " << std::boolalpha;
    std::cout << enable_multithreading << std::endl;

    // Merge LP and EF RandomSequence, init from clock for unique runs, and log.
    setRS(LP::LPRS());
    RS().setSeedFromClock();
    std::cout << "RandomSequence seed = " << RS().getSeed() << std::endl;
    

    // The number of Individuals in a population for evolutionary optimization.
    // By default it is divided into sqrt(individuals) breeding sub-populations.
    int individuals = EF::usingGA() ? 300 : 300;
    int subpops = std::round(std::sqrt(individuals));
    
    // Total number of Individual update steps. (Steady state update stepss. For
    // a generational GA, this corresponds to (max_evolution_steps / individuals)
    // generations. So 30000 / 300 = 100 "generation equivalents.")
    int max_evolution_steps = 30000;

    int ga_tree_size = 1 + FlockParameters::tunableParameterCount();
    
    // 20260205_gp_mts_40_60_to_60_60
    double start_max_tree_size = 60;
    double end_max_tree_size = 60;
    
    double smts = start_max_tree_size;
    int min_crossover_tree_size = EF::usingGP() ?   10 : 2;
    int max_crossover_tree_size = EF::usingGP() ? smts : ga_tree_size;
    int max_initial_tree_size   = EF::usingGP() ? smts : ga_tree_size;

    debugPrint(min_crossover_tree_size);
    debugPrint(max_crossover_tree_size);
    debugPrint(max_initial_tree_size);
    
    LP::Population* population = nullptr;

    // I would have just copied the FunctionSet objects, but that caused a
    // mysterious bug where GP::evoflockGpValidateTree() seemed to always
    // classify as not valid. Ended up changing the GA/GP side to return a
    // reference to ab FS object with modes pre-set.
    LP::FunctionSet& fs = (EF::usingGP() ?
                           GP::evoflockGpFunctionSet() :
                           GP::evoflockGaFunctionSet());
    //~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~
    // TODO 20260122 new generic tree maker with size and style constraints
    fs.setMinTreeSize(min_crossover_tree_size);
    fs.setMaxTreeSize(max_crossover_tree_size);
    //~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~ ~~ ~
    LP::FunctionSet::reset_smallest_init_tree_xxx();
    fs.print();

    // Hack to optionally visualize a previously logged result. Runs flock sim,
    // with graphics, for the GA FlockParameters or GP source code written
    // inline in this function's definition.
    visualizePreviouslyLoggedFlockParameters(fs);

    {
        std::cout << "Create population, individuals = " << individuals;
        std::cout << ", subpops/demes = " << subpops << std::endl;
        util::Timer t("Create population.");
        population = new LazyPredator::Population(individuals,
                                                  subpops,
                                                  max_initial_tree_size,
                                                  min_crossover_tree_size,
                                                  max_crossover_tree_size,
                                                  fs);
        if (EF::usingGP())
        {
            population->explicit_treeValue_in_evolutionStep = false;
            // injectHandWrittenCodeIntoPopulation(fs, population);
        }
    }

    LP::CountFunctionUsage usage;
    auto log_usage_counts = [&]()
    {
        usage.zeroEachCounter();
        usage.count(*population);
        auto log_count = [&](std::string name, int c)
        {
            std::string count = std::to_string(c);
            count.insert(count.begin(), 4 - count.length(), ' ');
            std::cout << count << " " << name << std::endl;
        };
        usage.applyToAllCounts(log_count);
    };

    {
        std::cout << "Run evolution for " << max_evolution_steps;
        std::cout << " steps." << std::endl;
        util::Timer t("Run evolution.");
        for (int i = 0; i < max_evolution_steps; i++)
        {
            // Exit if user interactively quits run.
            if (Draw::getInstance().exitFromRun()) { break; }

            // Ramp min/max tree size over duration of evo run.
            double fraction = float(i) / max_evolution_steps;
            double max_tree_size = util::interpolate(fraction,
                                                     float(start_max_tree_size),
                                                     float(end_max_tree_size));
            fs.setMaxTreeSize(std::round(max_tree_size));
            population->setMaxCrossoverTreeSize(std::round(max_tree_size));
            std::cout << "    ";  // "log_prefix"
            //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
            // TODO 20260608 adjust centerMaxDist() to maintain constant boid density
//            debugPrint(max_tree_size);
//            if (start_max_tree_size != end_max_tree_size)
//            {
//                debugPrint(max_tree_size);
//            }
            if (EF::usingGP()) { debugPrint(max_tree_size); }
            //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
            std::cout << std::endl;
            
            GP::save_fitness_time_series(*population);
            population->evolutionStep(GP::fitnessFunction, GP::scalarize_fitness);
            if ((population->getStepCount() % 100) == 0)
            {
                LP::Individual* individual = population->bestFitness();
                std::cout << individual->tree().to_string(true) << std::endl;
                log_usage_counts();
            }
            if (EF::usingGP()) { GP::logUsageSensorAPI(*population); }
            std::cout << std::endl;
            visualizeBestIfRequested(population);
        }
        //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
        // TODO 20260831 temp code to record data in SimsPerFit1vs4.csv
//        recordDataForSimsPerFit1vs4(population, t.elapsedSeconds());
        //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
    }
    
    // Save end of run data.
    auto record_top_10 = [&]()
    {
        std::cout << std::endl;
        std::cout << std::endl;
        for (int i = 0; i < 10; i++)
        {
            LP::Individual* individual = population->nthBestFitness(i);

            std::cout << std::endl << "**** ";
            std::cout << util::capitalize_word(util::ordinal_word(i));
            std::cout << " best end-of-run individual:" << std::endl << std::endl;
                        
            // For pop best, print formatted version of FlockParameters
            if ((i == 0) and (EF::usingGA()))
            {
                LP::GpTree t = individual->tree(); // Copy for non-const call.
                GP::fp_from_ga_tree(t).print();
                std::cout << std::endl;
            }

            std::cout << individual->tree().to_string(true) << std::endl;
            auto fitness = GP::run_flock_simulation(individual);
            debugPrint(fitness);
        }
    };
    
    if (not Draw::getInstance().exitFromRun()) { record_top_10(); }
    delete population;
    LP::Individual::leakCheck();
}


void runFlockEvolutionLoop()
{
    while (true) { runOneFlockEvolution(); };
}

// Handler for GUI's B key command to visualize "best" Individual.
void visualizeBestIfRequested(LP::Population* population)
{
    Draw& draw = Draw::getInstance();
    if (draw.getVisBestMode())
    {
        bool previous_emt_state = enable_multithreading;
        enable_multithreading = false;
        LP::Individual* individual = population->bestFitness();
        //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
        // TODO 20251011 return to debug speed control
        if (EF::usingGP())
        {
            auto tree_string = individual->tree().to_string(true, "    ");
            std::cout << "    Best individual's tree:" << std::endl;
            std::cout << tree_string << std::endl;
        }
        //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
        
        //~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~
        // TODO 20260713 skipThink only for visualization

        bool previous_draw_enable_state = Draw::getInstance().enable();
        Draw::getInstance().setEnable(true);
        int previous_obpf = override_boids_per_flock;
        
        //~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~
        // TODO 20261224 skip think refactor -- remove override_skip_think
//        int previous_ost = override_skip_think;
//        debugPrint(override_skip_think);
//        debugPrint(previous_ost);
        //~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~

        //~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~
        // TODO 20260417 combine computing centroid and setting it in all boids
//        if (murmuration_mode) { override_boids_per_flock = 500; }
        
        //~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~
        // TODO 20260705 use big population for mermuration mode.

//        if (murmuration_mode) { override_boids_per_flock = 300; }
        
        //~    ~    ~    ~    ~    ~    ~    ~    ~    ~    ~    ~    ~    ~
        // TODO 20260713 skipThink only for visualization

//        if (murmuration_mode) { override_boids_per_flock = 2000; }
//        if (murmuration_mode) { override_boids_per_flock = 4000; }
        
        //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
        // TODO 20261107 I think I having a hard time adjusting hyperparameters
        //               because the "B" (show sim with best FP) sims are much
        //               too large, which throws off density score.
        
//        if (murmuration_mode) { override_boids_per_flock = 2000; }
        
        //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~

        
//        if (murmuration_mode) { override_skip_think = 10; }
        //~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~
        // TODO 20260806 ok, try putting back centroid objective & behavior
//        if (murmuration_mode) { override_skip_think = 1; }
        //~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~
        
        //~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~
        // TODO 20261224 skip think refactor -- remove override_skip_think
//        debugPrint(override_skip_think);
        //~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~


        //~    ~    ~    ~    ~    ~    ~    ~    ~    ~    ~    ~    ~    ~

        //~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~

        //~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~
        
        
        //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
        // TODO 20261221 Try reviving this
        
        
//        if (predator_mode) { override_boids_per_flock = 3000; }
        
        //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
        // TODO 20261223 skip think refactor
        
        int previous_skip_think = skip_think;
        if (predator_mode)
        {
            override_boids_per_flock = 4000;
            skip_think = 2;
        }

        //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~

        //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

        GP::run_flock_simulation(individual, 1);
        override_boids_per_flock = previous_obpf;
        
        //~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~
        // TODO 20261224 skip think refactor -- remove override_skip_think
//        override_skip_think = previous_ost;
//        debugPrint(override_skip_think);
        //~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~   ~

        Draw::getInstance().setEnable(previous_draw_enable_state);
        enable_multithreading = previous_emt_state;
        draw.clearVisBestMode();
        
        
        //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
        // TODO 20261224 skip think refactor
        
        if (predator_mode) { skip_think = previous_skip_think; }
        
        //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~

        //~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~~ ~
    }
}

//~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~
// TODO 20260625 annotation selected boid's steerTowardCentroid()
bool pauseBeforeVisualizePreviousFS = false;
//bool pauseBeforeVisualizePreviousFS = true;
//~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~

// Tool to (optionally) visualize a previous logged result. For example, after
// an overnight evolution has completed, a result can be copied and pasted from
// the log into this function. Works for either GA FlockParameters or for GP
// tree/program's "source code." To visualize a given result: cut/paste from log
// into the body of this function (following the examples below) and comment out
// the "return" statement at the top. This function will then loop forever
// running the logged result.
void visualizePreviouslyLoggedFlockParameters(const LP::FunctionSet& fs)
{
    // Do nothing unless in visualize_previous_results_mode.
    if (not visualize_previous_results_mode) { return; }
    
    Draw& draw = Draw::getInstance();
    //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
    // TODO 20260601 test 20260601_ga_murm_no_out_vel with bigger flock
    std::cout<<"In EF::visualizePreviouslyLoggedFlockParameters()"<<std::endl;
    //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
    if (EF::usingGA())
    {
        // To visualize FlockParameters from a previous GA run
        
        //// Saved FP values from run (20250728_curve_0_10pc_80pc_1)
        //FlockParameters fp(98.0539, 92.3707, 56.2517, 51.0097, 29.2962,
        //                   96.414, 94.4825, 2.74096, 24.305, 34.2467,
        //                   -0.880103, -0.856635, 0.2645, 3.96972, 1.24912);
        
        // // Saved FP values from run 20260111_ga_regress_test (best fit 0.83)
        // FlockParameters fp(63.744, 81.2466, 43.4222, 28.0775, 16.4975,
        //                    91.6614, 81.1959, 2.53281, 6.47123, 10.1784,
        //                    -0.980982, -0.878616, 0.238952, 5.23155, 1.70729);
        
        // // Saved FP values from run 20260214_ga_no_obs_tweak_curvature_2
        // FlockParameters fp(96.1906, 93.11, 63.5963, 99.1355, 30.6651, 68.6572,
        //                    54.5162, 3.27533, 53.5294, 39.3137, -0.579767,
        //                 0.00972851, -0.825164, 27.2047, 1.90221);
        
        // Saved FP values from run 20260215_ga_no_obs_more_wip
        // FlockParameters fp(91.1072, 98.6429, 51.8598, 94.8959, 21.8851, 22.2565,
        //                    5.87154, 2.96989, 92.1022, 12.3065, -0.805401,
        //                    -0.112003, -0.74847, 63.9714, 3.51265);
        
        // Saved FP values from run 20260216_ga_no_obs_no_curve
        // FlockParameters fp(94.7771, 94.2979, 42.4511, 71.7522, 23.1819, 8.37409,
        //                    82.8308, 3.31166, 98.9976, 9.43775, -0.932242,
        //                    -0.702709, -0.867646, 68.5945, 3.52568);
        
        // Saved FP values from run 20260219_ga_no_obs_rand_init_vel_3
        // FlockParameters fp(80.8611, 96.1782, 43.7249, 88.7047, 13.5773,
        //                    43.4836,25.946, 2.92637, 93.1734, 18.2696,
        //                    -0.919836, -0.757193, -0.193814, 77.0225, 3.97704);

        // Saved FP values from run 20260221_ga_new_ret_to_center
        // FlockParameters fp(93.6905, 96.6739, 50.5408, 79.4269, 5.37308,
        //                    31.3867, 5.28867, 3.95184, 77.7457, 94.3708,
        //                    -0.799625, -0.381311, 0.459778, 89.8753, 7.80046);
        
        // Saved FP values from run 20260222_ga_new_sep_interval
        // FlockParameters fp(94.7861, 97.4638, 80.4171, 98.9001, 4.41346,
        //                    4.37725, 3.68332, 5.16365, 41.8653, 72.6479,
        //                    -0.959596, -0.644678, -0.922466, 23.399, 9.32508);
        
        // Saved FP values from run 20260223_ga_no_obs_with_clusters
        // FlockParameters fp(97.8651, 85.5172, 53.1979, 35.4656, 18.1132,
        //                    70.676, 37.4797, 4.60951, 9.27746, 11.7462,
        //                    -0.802592, -0.763088, -0.319223, 23.1518, 3.91158);
        
        // Saved FP values from run 20260223_ga_no_obs_with_clusters_2
        // FlockParameters fp(57.9653, 97.7476, 45.4349, 46.2576, 26.0211,
        //                    83.7814, 67.2956, 2.29827, 7.20329, 11.3791,
        //                    -0.768295, -0.859752, -0.775641, 85.0299, 3.03248);
        
        // Saved FP values from run 20260302_ga_no_obs_fix_PO
        // FlockParameters fp(93.7918, 97.5165, 83.4214, 1.16525, 41.807,
        //                    96.9971, 72.9859, 3.73492, 69.2881, 52.8236,
        //                    -0.37416, 0.813266, 0.448999, 56.8067, 1.5802);
        
        // Saved FP values from run 20260305_ga_murm+curve+cluster
        // FlockParameters fp(97.3895, 94.8641, 67.1557, 10.691, 78.6854,
        //                    92.6751, 84.6933, 36.453, 26.2615, 70.0312,
        //                    0.479107, 0.93305, -0.770313, 8.49056, 0.721249);
        
        // Saved FP values from run 20260306_ga_murm_40x_vol+curve+cluster
        // FlockParameters fp(70.4853, 91.1533, 60.5059, 45.6154, 34.6533,
        //                    91.0774, 96.0671, 2.73925, 4.86185, 20.5608,
        //                    -0.62327, 0.2073, 0.340471, 6.76677, 1.19798);

        // Saved FP values from run 20260418_ga_murm_param_tweak
        // FlockParameters fp(14.3525, 98.2618, 67.4173, 84.6732, 15.0438,
        //                    71.0199, 21.2444, 2.2782, 62.0336, 96.8648,
        //                    -0.905143, -0.906197, -0.318942, 67.6338, 1.27933);

        // Saved FP values from run 20260505_ga_murm_evo_param
        // FlockParameters fp({94.6537, 97.1757, 76.4246, 89.4007, 11.7499,
        //                     6.80415, 92.7606, 2.43355, 14.4502, 5.96147,
        //                     -0.424488, -0.125247, -0.886847, 69.5286,
        //                     3.75423, 49.5624, 36.2599, 92.8005});
        
        // Saved best FP values from run 20260511_ga_murm_min_frac
        // FlockParameters fp({80.6664, 84.5755, 80.7222, 68.0803, 26.7053,
        //                     36.1821, 9.62825, 2.05975, 89.7731, 90.1345,
        //                     -0.965851, 0.356241, -0.184357, 91.0539,
        //                     9.86365, 46.5262, 0.700153, 85.2107});
        
        // Saved best FP values from run 20260512_ga_murm_use_expt
        // FlockParameters fp({94.7641, 91.9363, 63.7496, 98.1078, 9.6187,
        //                     77.7354, 96.0103, 2.1662, 89.3659, 12.7148,
        //                     -0.883542, 0.0379527, -0.68233, 89.7384,
        //                     4.59969, 48.6678, 4.91045, 69.8889});

        // Saved best FP values from run 20260514_ga_murm_dyna_center
        // FlockParameters fp({72.5795, 92.6647, 74.488, 92.9831, 21.9784,
        //                     18.5211, 1.67698, 2.73893, 74.3763, 13.6239,
        //                     -0.507361, 0.116378, -0.796355, 23.0692,
        //                     2.25646, 49.6829, 2.40116, 41.5759});

        // Saved best FP values from run 20260515_ga_murm_no_curve_obj
        // FlockParameters fp({44.675, 94.5187, 39.4083, 39.8856, 6.08479,
        //                     83.4592, 86.7651, 2.31746, 5.12713, 55.4686,
        //                     -0.97556, -0.272121, -0.167653, 34.4743,
        //                     7.74094, 47.9288, 2.70664, 49.1599});

        // Saved best FP values from run 20260516_ga_murm_tweak_param_range
        // FlockParameters fp({88.9612, 71.7194, 42.074, 0.84605, 66.7022,
        //                     3.57806, 50.4041, 49.1, 5.60767, 58.5394,
        //                     0.615671, 0.976181, 0.466433, 93.8883,
        //                     3.59881, 29.9343, 1.96593, 16.1432});
        
        // Saved best FP values from run 20260517_ga_murm_tweak_param_range
        // FlockParameters fp({97.8688, 99.0719, 59.3638, 85.193, 10.8989,
        //                     3.10101, 13.1836, 2.26472, 77.4632, 92.831,
        //                     -0.863476, 0.0546438, -0.807519, 48.5438,
        //                     6.48802, 49.7779, 1.83679, 39.5206});

        // Saved best FP values from run 20260518_ga_murm_expt
        // FlockParameters fp({80.8952, 88.0454, 75.3132, 1.71313, 98.4244,
        //                     92.2101, 95.0413, 22.9778, 0.636451, 71.2487,
        //                     -0.769009, 0.898582, -0.136664, 90.4239,
        //                     3.38967, 47.2217, 2.83461, 56.3936});

        // Saved best FP values from run 20260520_ga_murm_no_random_centroid
        // FlockParameters fp({76.6822, 95.7527, 50.3573, 75.9461, 10.9027,
        //                     23.1812, 13.6745, 2.36192, 6.5394, 85.6075,
        //                     -0.936932, 0.0371708, -0.532074, 3.49794,
        //                     1.3531, 48.2294, 1.90271, 30.9173});

        // Saved best FP values from run 20260521_ga_murm_centroid_velocity
        // FlockParameters fp({81.8399, 93.0806, 36.0119, 43.931, 15.0976,
        //                     24.1014, 17.2065, 2.48293, 5.442, 84.9158,
        //                     -0.876558, -0.988123, 0.204049, 75.3648,
        //                     6.07002, 48.2284, 1.52215, 20.0814});

        // Saved best FP values from run 20260522_ga_murm_new_score
        // FlockParameters fp({80.5681, 93.185, 51.197, 64.3521, 10.1647,
        //                     30.1383, 37.6609, 2.21258, 35.4355, 72.4732,
        //                     -0.997584, -0.786088, 0.979533, 61.0075,
        //                     4.65929, 47.2678, 1.43407, 62.5916});

        // Saved best FP values from run 20260523_ga_murm_refactored
        // FlockParameters fp({86.9914, 98.9878, 45.7494, 66.1938, 7.91513,
        //                     69.1745, 8.13903, 2.16534, 73.3584, 94.5009,
        //                     -0.908106, -0.939498, 0.934986, 57.5063,
        //                     9.40786, 47.935, 1.40237, 91.5868});

        // Saved best FP values from run 20260523_ga_murm_no_velocity
        // FlockParameters fp({67.6349, 97.0842, 51.0182, 59.9569, 5.80385,
        //                     5.10904, 21.0246, 2.01136, 5.57006, 51.3922,
        //                     -0.931831, -0.916835, 0.269348, 74.2693,
        //                     7.19527, 48.1632, 1.9225, 69.3859});
        
        //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
        // TODO 20260526 test 20260526_ga_murm_adj_escape_heading with bigger flock
        
        // Saved best FP values from run 20260523_ga_murm_curvature_on
        // FlockParameters fp({64.8864, 94.1601, 43.1356, 42.3645, 8.80777,
        //                     49.7421, 14.0622, 2.25498, 6.28338, 66.4416,
        //                     -0.863101, -0.67368, 0.275353, 88.4203,
        //                     5.66381, 49.9535, 1.93114, 69.1544});

        // Saved best FP values from run 20260525_ga_murm_no_escape_vel
        // FlockParameters fp({61.3092, 88.0454, 32.771, 25.5647, 18.3933,
        //                     55.9217, 84.2697, 2.6064, 81.129, 22.2795,
        //                     -0.973852, -0.711805, 0.175394, 75.6662,
        //                     5.98547, 49.7585, 1.97701, 8.46627});
        
        // Saved best FP values from run 20260526_ga_murm_adj_escape_heading
        // FlockParameters fp({61.3092, 88.0454, 32.771, 25.5647, 18.3933,
        //                     55.9217, 84.2697, 2.6064, 81.129, 22.2795,
        //                     -0.973852, -0.711805, 0.175394, 75.6662,
        //                     5.98547, 49.7585, 1.97701, 8.46627});
        
        // Saved best FP values from run 20260527_ga_murm_more_centering
        // FlockParameters fp({31.0392, 92.6025, 59.7564, 61.9005, 27.1931,
        //                     42.9833, 21.6326, 2.54932, 10.0939, 60.52,
        //                     -0.979254, 0.0482417, -0.460304, 70.5717,
        //                     8.16347, 47.1778, 1.91867, 2.91618});

        // Saved best FP values from run 20260530_ga_murm_new_objective
        // FlockParameters fp({27.9975, 97.5234, 82.8278, 67.8816, 18.136,
        //                     24.2784, 31.5087, 2.78594, 14.7445, 37.0759,
        //                     -0.328644, -0.328231, -0.0754814, 36.6902,
        //                     6.70107, 48.3511, 1.82985, 0.599145});

        // Saved best FP values from run 20260601_ga_murm_no_out_vel
        // FlockParameters fp({29.777, 88.1738, 67.666, 38.9277, 18.0599,
        //                     97.265, 91.8457, 2.39932, 28.8533, 18.2052,
        //                     -0.782398, -0.379199, 0.0668237, 75.1048,
        //                     7.68098, 47.8333, 1.9006, 0.88659});

        // Saved best FP values from run 20260602_ga_murm_3_new_fp
        // FlockParameters fp({23.5875, 73.2938, 38.4922, 67.4696, 7.50207,
        //                     80.6678, 96.5334, 2.41975, 52.9937, 76.9248,
        //                     -0.887382, -0.085909, -0.829808, 65.6678,
        //                     2.73662, 44.9387, 1.90384, 4.75753, 0.913459,
        //                     0.251085, 0.501427});

        // Saved best FP values from run 20260603_ga_murm_reverse_slowing
        // FlockParameters fp({43.1343, 94.9653, 43.8608, 43.7723, 13.9062,
        //                     63.1034, 75.5174, 2.39903, 5.65152, 27.9135,
        //                     -0.823712, -0.588954, 0.228872, 24.2207,
        //                     1.00104, 44.7399, 1.92882, 6.27248, 0.311584,
        //                     0.0351969, 0.157518});

        // Saved best FP values from run 20260607_ga_murm_adjust_density
        // FlockParameters fp({29.1696, 74.6058, 32.9445, 40.1742, 5.07739,
        //                     45.4729, 21.9687, 2.5749, 14.2125, 66.3719,
        //                     -0.797268, -0.777954, 0.504381, 88.6072,
        //                     6.565, 39.9455, 1.50628, 2.74551, -0.557402,
        //                     0.0494514, 0.364301});

        // Saved best FP values from run 20260607_ga_murm_adjust_density
        // FlockParameters fp({41.3796, 92.344, 42.9878, 54.2326, 17.2815,
        //                     81.733, 96.2759, 2.2627, 97.0137, 62.6568,
        //                     -0.965195, -0.873262, 0.331639, 7.36768,
        //                     4.63413, 14.4471, 1.84435, 7.26177, -0.924752,
        //                     0.0165574, 0.329412});
        
        // Saved best FP values from run 20260609_ga_murm_ignore_unaligned
        // FlockParameters fp({37.8103, 92.9423, 50.351, 71.7843, 5.39694,
        //                     38.5116, 92.7048, 2.08736, 25.3785, 52.5458,
        //                     -0.506184, -0.854214, 0.869957, 69.5605, 6.83093,
        //                     23.9512, 1.89026, 9.93311, -0.734261, 0.0753744,
        //                     0.178261});

        // Saved best FP values from run 20260611_ga_murm_fix_for_sep
        // FlockParameters fp({33.1629, 99.6163, 0.0665019, 34.3899, 55.5842,
        //                     1.6567, 14.6102, 68.4548, 40.9983, 1.48856,
        //                     0.30279, -0.0640597, -0.0371724, 11.8859,
        //                     1.78334, 9.46372, 1.11051, 5.63369, -0.270475,
        //                     0.0150335, 0.0135678});


        // Saved best FP values from run 20260611_ga_murm_no_sac_fix
        // FlockParameters fp({43.9872, 86.9619, 67.0914, 71.2227, 17.2915,
        //                     81.0617, 73.2342, 2.02347, 33.498, 59.5138,
        //                     -0.996257, -0.578367, 0.254471, 86.6538,
        //                     9.3115, 26.8014, 1.63077, 5.62702, -0.931885,
        //                     0.0811591, 0.247335});

        // Saved best FP values from run 20260612_ga_murm_donut_hole_axis
        // FlockParameters fp({34.1201, 94.6847, 68.1119, 55.6504, 14.3364,
        //                     91.7654, 75.7028, 2.08918, 33.2772, 83.0976,
        //                     -0.990558, -0.283315, -0.440062, 39.5169,
        //                     2.28927, 15.0282, 1.55601, 5.24907, -0.458992,
        //                     0.150057, 0.466543});
        
        // Saved best FP values from run 20260616_ga_murm_anti_donut
        // FlockParameters fp({42.9423, 98.8431, 87.4705, 77.2623, 10.8257,
        //                     34.5899, 34.3558, 2.4724, 31.2697, 53.6106,
        //                     -0.787378, 0.0609405, 0.590016, 56.743,
        //                     8.51073, 23.6691, 1.91501, 5.32095, -0.753097,
        //                     0.0329083, 0.204359});
        
        // Saved best FP values from run 20260616_ga_murm_anti_donut_0_2
        // FlockParameters fp({39.7655, 77.3154, 65.3954, 25.0801, 43.0818,
        //                     7.67208, 81.9496, 2.4321, 81.9055, 94.994,
        //                     -0.225381, -0.859306, -0.376802, 94.6896,
        //                     8.20399, 47.5827, 1.76824, 6.1069, -0.87459,
        //                     0.0357764, 0.261688});

        // Saved best FP values from run 20260617_ga_murm_InNess_non_neg
        // FlockParameters fp({75.5789, 97.6831, 38.4632, 79.9093, 7.44685,
        //                     32.2224, 38.8311, 3.05728, 15.041, 47.1982,
        //                     -0.811191, -0.33146, -0.37649, 85.6968,
        //                     1.53713, 36.4044, 1.87102, 2.97235, 0.295929,
        //                     0.139953, 0.247997});

        // Saved best FP values from run 20260618_ga_murm_no_curve_boost
        // FlockParameters fp({49.6018, 79.3125, 43.4539, 21.25, 39.2122,
        //                     57.8057, 45.8854, 2.27324, 16.4968, 1.70522,
        //                     -0.950944, -0.187334, -0.14328, 93.4128,
        //                     0.365626, 48.1672, 1.77244, 1.0194, 0.272146,
        //                     0.104974, 0.0928162});

        // Saved best FP values from run 20260619_ga_murm_stop_density_adj
        // FlockParameters fp({18.8782, 94.4679, 85.1808, 16.9288, 65.2134,
        //                     30.3057, 91.3098, 2.71957, 16.5376, 35.9854,
        //                     0.252984, -0.217378, 0.129258, 57.634, 9.93525,
        //                     48.2666, 1.89866, 14.9117, 0.811644, 0.0764724,
        //                     0.195077});
        
        // Saved best FP values from run 20260621_ga_murm_fix_initPose
        // FlockParameters fp({25.8798, 91.128, 66.7921, 73.1955, 19.0353,
        //                     5.58319, 26.3711, 2.58225, 33.3171, 51.912,
        //                     -0.777807, -0.921582, -0.840182, 29.7588,
        //                     8.6607, 37.3203, 1.95872, 12.5221, 0.297009,
        //                     0.142382, 0.206578});

        // Saved best FP values from run 20260624_ga_murm_face_outward
        // FlockParameters fp({38.2494, 96.4766, 32.6476, 40.5122, 12.836,
        //                     59.8341, 27.8042, 2.10652, 76.5876, 66.4315,
        //                     -0.90675, 0.285309, -0.0509794, 75.4455,
        //                     1.03952, 16.0169, 1.82491, 6.10348, 0.517219,
        //                     0.172052, 0.155188});

        // Saved best FP values from run 20260701_ga_murm_retry_poorly_aligned
        // FlockParameters fp({24.3345, 89.6558, 55.3344, 88.8797, 18.2282,
        //                     23.52, 7.32941, 1.94558, 9.37577, 54.5579,
        //                     -0.677538, -0.92024, -0.641881, 48.4769,
        //                     7.44694, 17.3619, 1.99738, 8.7232, 0.403676,
        //                     0.225352, 0.311683});

        // Saved best FP values from run 20260702_ga_murm_aligned_thresh
        // FlockParameters fp({33.3162, 93.2145, 39.7751, 26.4942, 17.0202,
        //                     45.3041, 17.0165, 2.04144, 69.2959, 30.7305,
        //                     -0.879553, -0.87552, -0.543477, 68.9127,
        //                     0.883016, 36.198, 1.96473, 8.39168, 0.767759,
        //                     0.163439, 0.202948});

        // Saved best FP values from run 20260704_ga_murm_deemph_score
        // FlockParameters fp({16.4136, 84.8683, 48.0453, 33.7709, 28.0435,
        //                     7.78292, 25.0073, 2.38106, 84.8157, 91.9128,
        //                     -0.840901, 0.609479, 0.0750392, 59.1723,
        //                     3.98219, 21.1622, 1.84967, 24.8849, 0.42066,
        //                     0.000683475, 0.12666});

        // Saved best FP values from run 20260705_ga_murm_deemph_3_to_10
        // FlockParameters fp({13.8166, 99.7467, 48.6482, 45.6296, 28.3388,
        //                     75.9962, 31.8302, 3.55908, 43.0806, 54.3273,
        //                     0.671708, 0.76904, -0.83723, 37.0715,
        //                     0.352327, 26.2512, 1.88037, 13.5667, 0.968767,
        //                     0.0823908, 0.479566});

        // Saved best FP values from run 20260705_ga_murm_wider_dist_range
        // Note: I want to tag this as "pretty good" but not great.
        // FlockParameters fp({28.737, 93.3437, 79.4043, 33.7731, 30.5318,
        //                     28.6686, 32.567, 2.01342, 6.65827, 68.3297,
        //                     -0.986453, -0.982711, -0.0373494, 54.4517,
        //                     6.72244, 7.21255, 1.67303, 3.24235, 0.813466,
        //                     0.0937856, 0.508831});

        // Saved best FP values from run 20260707_ga_murm_inverted_exponential
        // FlockParameters fp({45.8709, 92.201, 43.9575, 89.562, 19.5672,
        //                     34.2522, 92.2603, 2.18338, 66.3786, 35.2458,
        //                     -0.751519, -0.96067, -0.821331, 3.50968,
        //                     5.17391, 5.59268, 1.9179, 6.37049, 0.68777,
        //                     0.0628003, 0.348716});
        
        // Saved best FP values from run 20260715_ga_murm_no_skipthink
        // FlockParameters fp({49.8458, 84.6639, 42.5257, 94.405, 24.6471,
        //                     52.3631, 64.6379, 2.27721, 5.06495, 75.1935,
        //                     -0.851845, -0.902276, 0.00360828, 28.1461,
        //                     6.88166, 2.14837, 1.77579, 5.20369, 0.796599,
        //                     0.165038, 0.344694});
        
        // Saved best FP values from run 20260802_ga_murm_manifold_2
        // FlockParameters fp({24.8298, 94.68, 80.9825, 81.347, 84.2592,
        //                     68.4585, 73.9261, 3.27182, 6.04222,
        //                     0.665354, -0.955761, -0.238802, 0.77756,
        //                     83.7043, 7.54248, 4.89924, 1.17606,
        //                     20.2546, 0.195805, 0.735643, 0.941494});
        
        // Saved best FP values from run 20260803_ga_murm_manifold_3
        // FlockParameters fp({19.8578, 94.6689, 84.7916, 43.1015, 43.3031,
        //                     5.94934, 70.6769, 2.37385, 6.50689, 19.0918,
        //                     -0.930057, -0.135725, -0.150607, 53.1263,
        //                     4.54067, 15.2742, 1.90937, 73.0926, 0.771522,
        //                     0.0147633, 0.582662});

        // Saved best FP values from run 20260807_ga_murm_new_centroid_behavior
        // FlockParameters fp({21.1744, 99.1969, 84.5473, 72.5734, 31.8913,
        //                     14.7115, 74.2143, 2.54586, 4.5935, 8.61831,
        //                     -0.907183, -0.425851, 0.969641, 87.4402,
        //                     6.6779, 46.6654, 1.9284, 84.5593, 0.304477,
        //                     0.437125, 0.148308});
        
        // Saved best FP values from run 20260810_ga_murm_centroid_score_03
        // This version recorded for ALIFE 2026 presentation slides.
        // FlockParameters fp({80.6216, 98.9733, 68.7651, 98.2395, 8.5418,
        //                     61.4942, 61.0828, 2.28219, 36.7693, 30.7322,
        //                     -0.952589, -0.873591, 0.805319, 50.6854,
        //                     7.63409, 42.9963, 1.75816, 39.9723, 0.270314,
        //                     0.250123, 0.932436});
        
        // Saved best FP values from run 20260813_ga_murm_smooth_plane_07
        // FlockParameters fp({55.4661, 99.6427, 80.7136, 89.6579, 19.0617,
        //                     8.83765, 11.7418, 3.26475, 89.1056, 65.5162,
        //                     -0.617491, -0.231962, 0.695704, 63.5697,
        //                     6.65252, 32.2689, 1.57743, 82.0562, 0.54128,
        //                     0.0935764, 0.952435});

        // Saved best FP values from run 20260814_ga_murm_evo_manifold_param
        // FlockParameters fp({64.1342, 91.6654, 73.0865, 90.7622, 9.60565,
        //                     49.6563, 5.23743, 2.7647, 19.7544, 67.9891,
        //                     -0.744581, -0.955327, 0.0820796, 8.4517,
        //                     2.21422, 30.3302, 1.78119, 20.6654, 0.123763,
        //                     0.407652, 0.466743});
        
        // Saved best FP values from run 20260815_ga_murm_store_plane_per_boid
        // FlockParameters fp({90.7277, 59.1941, 56.1236, 96.225, 10.2324,
        //                     44.3949, 72.0208, 2.76814, 10.7921, 95.2452,
        //                     -0.016864, -0.960717, -0.207063, 49.1812,
        //                     1.50814, 3.85361, 1.72867, 70.459, 0.0298349,
        //                     0.453945, 0.167521});
        
        // Saved best FP values from run 20260825_ga_murm_manifold_score
        // FlockParameters fp({94.1794, 99.241, 48.5187, 43.0059, 16.8818,
        //                     96.6694, 51.972, 2.14696, 54.605, 1.40219,
        //                     -0.867327, -0.631353, 0.834589, 24.8523,
        //                     3.70292, 48.7441, 1.71112, 54.8331, 0.281462,
        //                     0.05996, 0.183782});
                
        // Saved best FP values from run 20260825_ga_murm_manifold_score_3
        // FlockParameters fp({86.4532, 96.3334, 72.4392, 59.7222, 22.9937,
        //                     16.3045, 10.3285, 1.97198, 57.5973, 1.41003,
        //                     -0.344897, -0.0402314, 0.797583, 39.8294,
        //                     2.20833, 19.6932, 1.48472, 49.3354, 0.0561993,
        //                     0.393809, 0.605197});
        
        // Saved best FP values from run 20260906_ga_murm_10x_sim_pop
        // FlockParameters fp({93.0774, 82.3096, 43.138, 48.3765, 13.3446,
        //                     72.8708, 51.8012, 2.92731, 99.5295, 7.60025,
        //                     -0.964567, -0.0159354, 0.980691, 25.9475,
        //                     7.53847, 15.2021, 1.9944, 5.55988, 0.0370345,
        //                     0.04439, 0.307304});
        
        // Saved best FP values from run 20260906_ga_murm_5x_sim_pop
        // FlockParameters fp({91.1486, 97.0807, 55.9731, 87.1233, 2.97699,
        //                     41.8159, 35.3071, 2.62889, 95.4553, 95.0864,
        //                     -0.820193, -0.748972, 0.594211, 38.9565,
        //                     3.90494, 44.8738, 1.37631, 76.4729, 0.0452195,
        //                     0.855091, 0.0898227});
        
        // Saved best FP values from run 20260906_ga_murm_fix_approx_plane
        // FlockParameters fp({65.526, 91.9577, 51.7729, 79.0655, 0.739911,
        //                     8.21947, 51.1366, 3.06915, 31.5526, 73.534,
        //                     -0.795571, -0.969805, 0.07487, 91.1783,
        //                     0.205837, 23.7056, 1.97422, 18.8747,
        //                     0.0186537, 0.780028, 0.787636});
        
        // Saved best FP values from run 20260911_ga_murm_new_manifold_score
        // FlockParameters fp({74.3531, 98.4527, 46.922, 72.226, 4.06004,
        //                     18.3368, 73.0241, 2.60081, 44.676, 66.1557,
        //                     -0.810327, -0.940605, -0.566079, 15.5466,
        //                     4.69712, 36.8232, 1.51684, 82.2004, 0.0320561,
        //                     0.0698028, 0.451804});
        
        // Saved best FP values from run 20260911_ga_murm_uniform_cent_score
        // FlockParameters fp({64.1909, 98.3177, 68.416, 90.7684, 1.64565,
        //                     27.5045, 92.7362, 2.12664, 18.8126, 88.5102,
        //                     -0.885245, -0.963309, -0.106566, 90.1209,
        //                     1.49962, 37.134, 1.69438, 68.8411, 0.101773,
        //                     0.688531, 0.0381261});
        
        // Saved best FP values from run 20260913_ga_murm_to_cent_when_outbound
        // FlockParameters fp({86.9217, 86.6591, 56.3106, 68.2509, 2.83079,
        //                     35.6366, 86.8859, 2.24228, 60.3239, 75.5524,
        //                     -0.856361, -0.671799, -0.0437539, 68.9765,
        //                     3.22642, 27.7987, 1.31201, 41.0895, 0.0457202,
        //                     0.813601, 0.933783});
        
        // Saved best FP values from run 20260914_ga_murm_tweak_TowardCentroid_v3
        // FlockParameters fp({63.576, 93.3162, 55.6051, 52.8443, 5.67446,
        //                     75.0135, 10.9963, 2.25209, 68.6616, 90.1373,
        //                     -0.903679, 0.136535, 0.535923, 17.6932,
        //                     2.30834, 21.0137, 1.42478, 79.5345, 0.0294618,
        //                     0.22269, 0.329968});
        
        // Saved best FP values from run 20260917_ga_murm_tune_anti_donut_hole
        // FlockParameters fp({96.7795, 94.6618, 81.6187, 65.9294, 0.162333,
        //                     38.2249, 21.4856, 1.93228, 29.1105, 67.9278,
        //                     -0.799061, -0.816402, -0.93844, 43.1481,
        //                     5.97883, 3.77211, 1.66532, 46.2998, 0.156128,
        //                     0.518358, 0.601389});
        
        // Saved best FP values from run 20260917_ga_murm_enough_jiggle_03_to_02
        // FlockParameters fp({64.8474, 92.3363, 44.437, 76.7676, 0.337323,
        //                     10.549, 60.9972, 2.26667, 48.0627, 27.7182,
        //                     -0.918118, -0.918184, -0.261904, 6.00552,
        //                     2.16409, 15.7198, 1.87228, 58.0778, 0.05792,
        //                     0.985117, 0.560822});

        // Saved best FP values from run 20260918_ga_murm_farness_05_to_03
        // FlockParameters fp({79.0482, 88.9208, 51.0767, 78.3203, 2.52964,
        //                     31.1507, 87.7312, 2.07426, 24.8421, 14.057,
        //                     -0.493774, -0.903136, -0.415672, 1.33317,
        //                     2.43229, 36.3388, 1.6581, 41.1128, 0.0277898,
        //                     0.102002, 0.729913});

        // Saved best FP values from run 20260919_ga_murm_allow_less_manifold_dist
        // FlockParameters fp({95.294, 90.065, 46.689, 53.6358, 0.636699,
        //                     12.4929, 5.9585, 2.10064, 9.96472, 14.9706,
        //                     -0.864903, -0.610923, 0.367173, 38.0237,
        //                     0.364554, 16.2971, 1.10454, 41.5959, 0.130546,
        //                     0.740235, 0.776882});

        // Saved best FP values from run 20260920_ga_murm_revert_heading_away
        // FlockParameters fp({67.6838, 73.7707, 54.2905, 61.3709, 0.177133,
        //                     76.1276, 79.324, 2.05492, 30.2309, 93.0639,
        //                     -0.910008, -0.944198, 0.485371, 77.9386,
        //                     8.89312, 20.3317, 1.153, 65.73, 0.144615,
        //                     0.675688, 0.158847});

        // Saved best FP values from run 20260922_ga_murm_add_back_heading_away
        // FlockParameters fp({97.5374, 96.9989, 56.0619, 55.8874, 0.0876186,
        //                     39.2949, 81.8571, 2.05814, 13.3781, 11.1687,
        //                     -0.863084, -0.792452, -0.320875, 70.6433,
        //                     7.10675, 16.189, 1.83229, 62.7817, 0.121626,
        //                     0.857078, 0.879035});
        
        // Saved best FP values from run 20260923_ga_murm_restore_sep_score
        // FlockParameters fp({93.558, 95.2189, 57.0349, 58.7954, 0.0777719,
        //                     96.0724, 41.0339, 1.9746, 67.3857, 71.7696,
        //                     -0.778077, -0.993364, -0.654883, 53.7109,
        //                     1.6927, 45.9539, 1.16906, 54.0816, 0.126804,
        //                     0.278191, 0.924969});

        // Saved best FP values from run 20260924_ga_murm_allow_more_sep_2_6
        // FlockParameters fp({81.8129, 95.1294, 49.07, 41.8677, 1.33824,
        //                     11.4361, 86.5407, 1.97817, 49.3125, 62.6628,
        //                     -0.968906, 0.161025, 0.167527, 15.6733, 5.83678,
        //                     47.0431, 1.27839, 52.6233, 0.142122, 0.815513,
        //                     0.583558});

        // Saved best FP values from run 20260926_ga_murm_max_near_2_to_1
        // (This was pretty good, diffuse flock, with long transient "folds")
        // FlockParameters fp({91.1059, 97.9004, 89.3908, 66.9782, 67.2186,
        //                     28.7607, 48.3499, 35.8539, 24.8191, 43.6992,
        //                     -0.791802, -0.560356, -0.0767214, 52.3738,
        //                     9.18808, 47.5319, 1.6614, 81.3793, 0.0983593,
        //                     0.404118, 0.129849});
        
        // Saved best FP values from run 20260927_ga_murm_max_near_1_to_3
        // (Generally good. multiple blobs that merge and split. long transients)
        // FlockParameters fp({95.7677, 82.1399, 63.6482, 65.7031, 0.684546,
        //                     0.909002, 35.6237, 1.98405, 44.9446, 18.7284,
        //                     -0.81988, -0.852757, -0.173611, 90.6706,
        //                     4.74543, 38.9639, 1.18292, 81.4037, 0.130969,
        //                     0.839481, 0.786213});
        
        // Saved best FP values from run 20261005_ga_murm_per_boid_centroid
        // (always returning 0,0,0 for per_boid_centroid ?!)
        // FlockParameters fp({83.9665, 90.3734, 50.4425, 42.1214, 2.80843,
        //                     62.8313, 62.323, 2.34177, 45.8501, 19.1711,
        //                     -0.948253, 0.00743547, -0.356282, 63.7951,
        //                     1.75133, 42.8185, 1.66463, 83.8254, 0.139405,
        //                     0.576368, 0.682982});

        // Saved best FP values from run 20261007_ga_murm_pbc_fix
        // (Great long term transients. Too much empty space. Worm-like groups.)
        // FlockParameters fp({55.8404, 92.9805, 55.8721, 38.5669, 40.6863,
        //                     47.0832, 56.8488, 2.59162, 93.4696, 10.3666,
        //                     -0.834082, -0.501537, 0.608296, 3.68832,
        //                     6.3607, 31.0104, 1.89217, 98.5089, 0.0977344,
        //                     0.608581, 0.147269});

        // Saved best FP values from run 20261007_ga_murm_pbc_fix
        // (too compact)
        // FlockParameters fp({57.7021, 91.0198, 79.1562, 54.2571, 28.6636,
        //                     38.6893, 66.457, 2.23716, 82.7597, 98.3973,
        //                     -0.610903, 0.299638, 0.554365, 56.7624,
        //                     1.1212, 2.67482, 1.34719, 89.5803, 0.646036,
        //                     0.87076, 0.110068});

        // Saved best FP values from run 20261007_ga_murm_pbc_fix
        // (Hmm seems nice. Long transients, merges and diverges.)
        // FlockParameters fp({95.9833, 89.1522, 76.6335, 47.4269, 18.2749,
        //                     8.1471, 36.0006, 2.85774, 17.2384, 2.50537,
        //                     -0.775018, -0.703174, 0.929372, 81.4308,
        //                     4.96927, 33.5301, 1.42094, 83.5019, 0.0520144,
        //                     0.151142, 0.706112});
        
        // Saved best FP values from run 20261013_ga_murm_pbc_for_cent_dist_score
        // (Maybe narrowing in on a good set of base murmuration parameters.)
        // FlockParameters fp({81.0517, 92.0485, 54.2134, 68.0406, 2.36522,
        //                     21.3786, 50.9077, 2.24629, 13.4375, 57.4925,
        //                     -0.875683, -0.798836, -0.60282, 85.53,
        //                     3.95352, 20.1177, 1.22082, 73.327, 0.446286,
        //                     0.153118, 0.764166});

        // Saved best FP values from run 20261014_ga_murm_pbc_for_cent_dist_score_08
        // (Still too spread out.)
        // FlockParameters fp({63.6801, 86.9626, 40.2841, 48.2512, 2.59377,
        //                     30.7651, 52.1453, 2.23736, 89.515, 54.9459,
        //                     -0.910218, -0.922783, -0.656956, 65.1088,
        //                     4.76264, 48.1118, 1.62328, 86.5164, 0.591492,
        //                     0.949861, 0.57845});
        
        // Saved best FP values from run 20261015_ga_murm_blend_2_centroids
        // (Not enough "global centroid"?)
        // FlockParameters fp({58.6103, 98.3454, 55.8635, 69.8337, 7.60085,
        //                     94.0295, 49.6258, 3.33159, 80.9691, 42.8004,
        //                     -0.89451, -0.905333, -0.437788, 94.9996,
        //                     1.83965, 30.6227, 1.11405, 99.8557, 0.734875,
        //                     0.41869, 0.837123});

        // Saved best FP values from run 20261016_ga_murm_centroid_blend_07
        // (Too compressed?)
        // FlockParameters fp({93.5122, 95.0734, 65.2276, 71.3496, 15.0215,
        //                     82.2036, 65.9484, 3.05301, 29.4188, 0.83012,
        //                     -0.942834, -0.5137, 0.647759, 71.8273,
        //                     2.59269, 32.8314, 1.68532, 69.5083, 0.34939,
        //                     0.138144, 0.0517237});
        
        // Saved best FP values from run 20261017_ga_murm_cent_blend_06_dist_scale_08
        // (Too spread out?)
        // FlockParameters fp({67.1707, 94.8416, 78.1082, 58.7319, 27.6591,
        //                     18.3883, 46.89, 2.76328, 57.5884, 34.2025,
        //                     -0.253065, 0.043658, 0.378718, 67.4478,
        //                     6.3026, 49.2777, 1.45151, 93.1993, 0.191601,
        //                     0.872844, 0.920237});

        // Saved best FP values from run 20261017_ga_murm_cent_blend_06_dist_scale_06
        // ()
        // FlockParameters fp({57.9525, 86.6185, 71.1318, 42.4027, 12.4634,
        //                     42.6137, 75.4824, 2.45901, 84.6595, 2.93688,
        //                     -0.96075, 0.153568, 0.55676, 4.16788,
        //                     2.99865, 13.3744, 1.06284, 96.9604, 0.809296,
        //                     0.801659, 0.841637});

        // Saved best FP values from run 20261018_ga_murm_cent_blend_06_dist_scale_07
        // ()
        // FlockParameters fp({56.6898, 95.4059, 61.776, 53.4552, 14.9512,
        //                     31.824, 32.7552, 3.01195, 51.3896, 2.43534,
        //                     -0.92373, 0.0663624, 0.761259, 39.606,
        //                     3.02882, 38.5175, 1.79029, 76.2449, 0.354588,
        //                     0.202012, 0.461432});

        // Saved best FP values from run 20261019_ga_murm_init_toward_origin_bug
        // (AHA! direction vs position in from-to)
        // (But still getting bad centroidAntiDonutScore, try tweaking that?)
        // FlockParameters fp({99.4626, 91.9569, 40.5606, 98.8312, 7.03269,
        //                     4.75024, 31.8399, 3.16874, 47.3947, 25.4626,
        //                     -0.821323, -0.844557, 0.366421, 20.9816,
        //                     8.35263, 26.2545, 1.097, 90.2277, 0.651235,
        //                     0.289539, 0.622153});

        // Saved best FP values from run 20261020_ga_murm_donut_02_to_03
        // (AHA! direction vs position in from-to)
        // (But still getting bad centroidAntiDonutScore, try tweaking that?)
        // FlockParameters fp({92.1122, 94.5379, 68.959, 87.964, 24.2417,
        //                     35.919, 32.9889, 2.21386, 16.4516, 10.4711,
        //                     -0.526217, 0.490771, 0.229172, 54.3628,
        //                     8.07099, 28.5652, 1.01695, 86.7331, 0.718106,
        //                     0.208374, 0.790204});
        
        // Saved best FP values from run 20261103_ga_murm_use_density_score
        // (Too dense using target score 500-1500)
        // FlockParameters fp({88.0197, 92.1784, 47.4502, 98.6506, 15.7526,
        //                     29.4356, 56.7093, 2.41112, 8.42375, 66.1467,
        //                     -0.690546, 0.468936, 0.817885, 99.5807,
        //                     8.8505, 27.8506, 1.45538, 98.716, 0.676253,
        //                     0.507441, 0.253903});
        
        // Saved best FP values from run 20261103_ga_murm_density_500_to_1000
        // ()
        // FlockParameters fp({64.9401, 92.1808, 61.6423, 34.8766, 39.9109,
        //                     62.9179, 96.9704, 2.42329, 7.4851, 11.5878,
        //                     -0.229319, 0.472085, 0.459535, 34.1031,
        //                     1.78935, 22.9006, 1.50408, 93.6232, 0.658155,
        //                     0.54178, 0.120565});
        
        // Saved best FP values from run 20261107_ga_murm_new_evo_params_no_donut
        // (no anti-donut but again saw donut-like circulation)
        // FlockParameters fp({77.9593, 93.8822, 37.6435, 65.7901, 4.50677,
        //                     77.7338, 93.7442, 3.3485, 9.84127, 88.2727,
        //                     -0.831002, -0.961651, 0.274453, 80.1687,
        //                     4.80068, 30.8351, 1.86904, 4.24314, 0.0676984,
        //                     0.209114, 0.721401, 36.0969, -0.408324,
        //                     0.741867, 90.9231});
        
        // Saved best FP values from run 20261108_ga_murm_jiggle_thresh_0.05
        // (added back anti-donut at reduced strength 0.02 to 0.01 to 0.05)
        // FlockParameters fp({75.2427, 84.8002, 51.0045, 98.7549, 11.6959,
        //                     7.44921, 37.4158, 3.92942, 9.50835, 43.5335,
        //                     -0.528533, -0.954913, -0.337279, 54.8692,
        //                     6.17728, 34.56, 1.93899, 26.0569, 0.9977,
        //                     0.705353, 0.578684, 36.7994, -0.61614,
        //                     0.731924, 95.8165});
                
        // Saved best FP values from run 20261109_ga_murm_add_back_manifold
        // (looks good)
        // (fitness seemed low overall, maybe anti-donut is unneeded?)
        // FlockParameters fp({72.4335, 93.1421, 55.199, 74.4253, 1.25694,
        //                     38.6123, 68.3351, 2.13869, 12.8475, 33.0869,
        //                     -0.749446, -0.798531, 0.78904, 65.3191, 5.84799,
        //                     49.2543, 1.85476, 55.7016, 0.0949222, 0.979381,
        //                     0.191004, 36.7506, -0.525939, 0.483185, 92.7727});
        
        // Tuesday day run: pretty nice motion, but not dense enough, final
        // fit = 0.41, planning to try one with adjusted density score
        
        //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
        // TODO 20261113_ga_murm_no_manifold with bigger flock
        
        // Saved best FP values from run 20261113_ga_murm_no_manifold
        // (looks good)
        // ()
        // FlockParameters fp({95.5086, 65.5316, 49.286, 40.7364, 27.129,
        //                     49.6726, 77.638, 2.82145, 80.6249, 86.0448,
        //                     -0.483862, -0.354051, 0.356691, 30.2889,
        //                     9.22137, 14.2588, 1.06187, 58.1826, 0.881011,
        //                     0.382762, 0.652778, 29.8308, -0.60443,
        //                     0.278795, 94.883, 6.46374, 2.42339, 0.760073});
        
        // Saved best FP values from run 20261114_ga_murm_no_manifold_adj_density
        // ()
        // FlockParameters fp({77.5962, 99.4202, 85.3728, 68.2301, 43.9337,
        //                     83.1118, 86.5898, 3.04734, 46.9205, 89.7539,
        //                     -0.249326, -0.0278363, 0.327519, 78.1768,
        //                     4.94716, 37.2797, 1.35563, 95.8683, 0.536246,
        //                     0.0624437, 0.818934, 26.4096, -0.608411,
        //                     0.791554, 85.4966, 6.14235, 2.04138, 0.860017});
        
        // Saved best FP values from run 20261115_ga_murm_add_murm_cent_blend
        // (Pretty good mixing/swirling, too much tube rolling (donut))
        // FlockParameters fp({93.6141, 99.2932, 55.8522, 80.1465, 25.8731,
        //                     51.9215, 87.2523, 2.21912, 14.4294, 54.6644,
        //                     -0.529816, 0.501047, 0.571011, 13.2458, 9.07604,
        //                     41.1711, 1.76539, 4.82892, 0.473365, 0.494241,
        //                     0.220398, 26.201, -0.593077, 0.79946, 96.5311,
        //                     2.50256, 1.91048, 0.962399, 0.572441});

        // Saved best FP values from run 20261116_ga_murm_remove_parallel_for_sep
        // (completely random spherical shell of boids, need enforce alignment)
        // FlockParameters fp({95.7047, 80.0163, 56.5783, 4.26553, 65.6995,
        //                     83.3435, 82.0458, 23.3434, 71.7315, 69.6914,
        //                     0.642205, 0.882844, 0.609118, 99.1072, 7.64005,
        //                     49.5212, 1.60538, 19.1325, 0.705932, 0.300515,
        //                     0.469027, 25.8952, -0.204144, 0.128773, 88.0078,
        //                     0.717679, 3.31005, 0.855247, 0.357597});

        // Saved best FP values from run 20261117_ga_murm_cosine_not_binary
        // (better, but still a lot of random-sphere, then tiny bit of "snakes")
        // FlockParameters fp({70.5284, 78.6859, 66.3886, 21.0028, 58.0601,
        //                     41.4142, 46.1101, 2.98715, 79.7813, 74.6732,
        //                     -0.100167, 0.0341406, 0.438288, 89.0785,
        //                     5.72062, 49.1296, 1.47431, 6.38622, 0.208377,
        //                     0.349596, 0.598369, 32.0847, -0.22594, 0.158459,
        //                     84.3349, 4.90907, 2.26532, 0.807427, 0.0544653});
        
        // Saved best FP values from run 20261117_ga_murm_reduce_density
        // (nice continuously evolving shape, but sort of ropey/snakey)
        // FlockParameters fp({67.8223, 97.2227, 61.1285, 33.9594, 38.2551,
        //                     36.6102, 10.5088, 2.2779, 88.2188, 31.5796,
        //                     0.0261463, 0.558064, 0.449553, 32.4667, 5.89319,
        //                     30.1139, 1.11677, 58.2245, 0.475524, 0.395401,
        //                     0.727159, 26.5664, -0.429242, 0.0306464,
        //                     98.7704, 4.81078, 3.22779, 0.820557, 0.345785});
        
        // Saved best FP values from run 20261118_ga_murm_sep_weighted_align
        // (good, perhaps a new high water mark, perhaps too much donut-ing)
        // FlockParameters fp({72.0622, 96.7504, 79.1791, 70.1722, 14.4507,
        //                     45.3506, 9.52986, 2.89587, 97.9214, 34.0664,
        //                     -0.213943, -0.729199, 0.0720571, 69.6795,
        //                     7.47025, 49.3175, 1.15678, 5.16815, 0.471128,
        //                     0.795022, 0.657832, 23.7388, -0.534055, 0.719416,
        //                     99.2499, 17.7547, 3.43005, 0.85161, 0.325657});

        // Saved best FP values from run 20261120_ga_murm_reduce_curvature
        // (good, goes to ropey/snakey but with interesting bends and changes)
        // FlockParameters fp({92.5399, 97.5241, 69.2167, 34.8476, 29.9224,
        //                     83.4871, 53.7444, 2.68785, 30.1802, 57.3849,
        //                     -0.126073, -0.81021, 0.391499, 10.0633,
        //                     3.47906, 23.0806, 1.62226, 32.0154, 0.677806,
        //                     0.19114, 0.50008, 32.1087, -0.206445, 0.352328,
        //                     80.933, 3.77664, 2.36929, 0.874254, 0.220773});
        
        // Saved best FP values from run 20261121_ga_murm_increase_density
        // (low fitness, a disordered sphere surface, uninteresting, no swoop)
        // FlockParameters fp({70.1896, 64.3935, 84.1653, 25.6238, 85.3104,
        //                     51.1274, 92.569, 86.6726, 39.9145, 88.9641,
        //                     0.0910838, 0.677095, 0.50268, 82.7716, 4.59453,
        //                     40.431, 1.51021, 16.3202, 0.63364, 0.816954,
        //                     0.834741, 28.6234, 0.057396, 0.151569, 97.0001,
        //                     1.12415, 2.99365, 0.749013, 0.0355546});
        
        // Saved best FP values from run 20261123_ga_murm_revert_to_last_week
        // (Tried to get back to 20261118 before moving on to predator version,
        //  good, not great, a bit of donut-ing and ropey/snakey.)
        // FlockParameters fp({88.9157, 98.2943, 77.1271, 54.1137, 44.1419,
        //                     44.7891, 57.0735, 2.54742, 43.2011, 89.0351,
        //                     -0.333717, 0.319527, 0.316954, 21.2356, 3.50943,
        //                     3.39, 1.17779, 59.6066, 0.0163912, 0.962508,
        //                     0.0102652, 22.7495, -0.186785, 0.392854, 88.791,
        //                     2.19698, 4.35782, 0.901701, 0.522509});
        
        //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
        // TODO 20261124_ga_murm_regress_to_pre_murm with bigger flock
        
//        // Saved best FP values from run 20261124_ga_murm_regress_to_pre_murm
//        // (Ran EF boids classic. Got best EOR fitness of 0.91 !)
//        FlockParameters fp({85.2534, 77.1774, 35.0879, 28.1128, 6.85523,
//                            81.6045, 61.9496, 2.26453, 76.7931, 75.873,
//                            -0.881732, -0.417548, 0.197702, 1.15667,
//                            0.892095, 24.6748, 1.74948, 70.5379, 0.743294,
//                            0.832747, 0.16366, 1.12499, -0.573124, 0.590733,
//                            60.4566, 60.1125, 7.01679, 0.564825, 0.854142});
        
//        // TODO 20261125 DELETEME very temp
//        // Wednesday, Nov 25, 5:06pm
//        // (nice subflock organization, but they quickly dispersed apart)
//        FlockParameters fp({99.3574, 97.6715, 47.1666, 92.8453, 30.0783, 13.8351, 43.7082, 2.79164, 6.99293, 20.2996, -0.363409, -0.892245, 0.222281, 38.2295, 9.99194, 11.4718, 1.11338, 52.419, 0.0415676, 0.198323, 0.107806, 32.5757, -0.899263, 0.282885, 8.65499, 24.5704, 9.59706, 0.0798944, 0.22907});

//        // TODO 20261125 DELETEME very temp
//        // Wednesday, Nov 25, 11:20pm
//        // (stayed near origin but just a disorganized ball)
//        FlockParameters fp({94.5348, 94.4229, 57.9275, 7.50517, 97.6739, 67.6306, 82.2362, 56.0589, 93.394, 76.127, 0.530668, 0.99582, -0.955751, 64.6943, 5.61532, 13.8964, 1.90613, 50.3162, 0.153449, 0.243184, 0.535052, 40.6648, -0.0318264, 0.938856, 7.94958, 53.5357, 6.97967, 0.0440484, 0.835467});

        //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
        // TODO 20261127 WIP on "isolated boid" for predator_mode

//        // Saved best FP values from run 20261126_ga_pred_density_and_align
//        // (not bad, good cohesion, non-boring, stays near origin)
//        FlockParameters fp({94.6231, 87.0968, 48.6104, 85.3298, 30.1673,
//                            93.0652, 8.31636, 2.84543, 78.2942, 60.7959,
//                            -0.141169, -0.969641, 0.664529, 55.2696,
//                            0.533494, 4.03134, 1.10311, 96.4217, 0.703451,
//                            0.9619, 0.777942, 22.7816, 0.912327, 0.199185,
//                            43.1046, 7.52689, 3.62254, 0.462131, 0.553217});
  
        // TEMP!!!
        
        
//        // Saved best FP values from run 20261127
//        // ()
//        FlockParameters fp({96.3449, 80.5059, 38.7877, 87.3538, 27.1603, 20.1756, 5.30158, 3.26301, 9.09824, 12.1702, -0.469065, -0.996627, -0.771276, 19.987, 7.51549, 37.552, 1.94945, 55.3974, 0.291221, 0.209345, 0.838284, 27.9485, -0.570666, 0.458268, 17.8913, 69.8141, 7.05592, 0.707421, 0.140035});

//        // Saved best FP values from run 20261127b
//        // ()
//        FlockParameters fp({63.1403, 88.6616, 58.699, 58.9453, 55.3771, 53.1627, 33.779, 4.1538, 71.8399, 7.73041, -0.258313, -0.842923, 0.474787, 14.0291, 5.03607, 42.7867, 1.36319, 21.163, 0.749311, 0.0286255, 0.883618, 7.20948, -0.760518, 0.537173, 67.6232, 46.4621, 8.01279, 0.894374, 0.407449});

        // Saved best FP values from run 20261128_ga_pred_less_dense
        // ()
        // FlockParameters fp({87.5584, 82.18, 71.8478, 62.5767, 55.9779,
        //                     76.6664, 60.7985, 3.57639, 21.7189, 37.9602,
        //                     -0.0846235, -0.824934, 0.488873, 83.569,
        //                     3.31669, 40.6702, 1.49254, 69.2927, 0.337716,
        //                     0.781925, 0.877046, 1.11882, -0.847028, 0.556422,
        //                     25.7729, 83.4321, 3.33709, 0.103532, 0.854927});

        
        //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~

        // Saved best FP values from run 20261128_ga_pred_no_align_obj
        // (Pretty good overall, curvy and energetic, one dense swirling glob)
        // FlockParameters fp({93.8091, 96.8052, 57.5452, 57.8034, 43.2016,
        //                     80.0619, 33.3132, 2.61022, 8.86762, 8.58562,
        //                     -0.344055, -0.982801, 0.656446, 54.0459, 2.10518,
        //                     7.31168, 1.77544, 38.9119, 0.761689, 0.702166,
        //                     0.249524, 1.66081, 0.5296, 0.33489, 43.5465,
        //                     44.3957, 8.84438, 0.501599, 0.107959});
        
        // Saved best FP values from run 20261203_ga_pred_tweak_density_0007
        // (too stringy/ropey/snakey)
        // FlockParameters fp({91.1044, 89.3706, 51.4237, 61.5648, 52.532,
        //                     5.66122, 34.9095, 2.60056, 64.4615, 9.92898,
        //                     -0.679932, -0.461319, 0.172202, 32.7546, 2.42501,
        //                     1.71183, 1.24318, 84.0176, 0.914719, 0.332941,
        //                     0.192199, 9.5645, -0.255692, 0.71193, 73.4866,
        //                     19.9662, 2.84544, 0.606866, 0.361909});

        // Saved best FP values from run 20261203_ga_pred_tweak_density_0011
        // (very nice improvisation motion/shapes, still too ropey/snakey)
        // FlockParameters fp({72.228, 71.5983, 50.2926, 50.5697, 48.058,
        //                     33.6338, 58.7596, 2.8652, 18.8935, 7.09494,
        //                     -0.0447014, -0.965645, 0.487334, 47.1375, 4.44428,
        //                     37.2386, 1.27234, 71.6575, 0.872475, 0.582017,
        //                     0.629575, 7.60637, -0.0975273, 0.140583, 25.7057,
        //                     1.77308, 3.2309, 0.785757, 0.392267});

        // Saved best FP values from run 20261207_ga_pred_new_local_density
        // (Still snakey but I guess thicker snakes?)
        // FlockParameters fp({84.6185, 98.0424, 62.0427, 51.3025, 48.5604,
        //                     69.8324, 60.5038, 2.44607, 79.2472, 7.20755,
        //                     -0.597876, -0.890256, 0.541442, 68.6799, 9.37827,
        //                     2.31749, 1.99668, 91.139, 0.659753, 0.0768312,
        //                     0.840255, 24.5859, -0.311718, 0.877049, 56.3755,
        //                     13.0304, 3.67796, 0.616468, 0.0628953});

        // Saved best FP values from run 20261209_ga_pred_local_density_0065
        // (Still snakey but I guess thicker snakes?)
        // FlockParameters fp({96.0797, 91.0058, 59.6646, 76.7341, 30.6635,
        //                     84.6878, 4.59545, 2.46917, 63.057, 6.67883,
        //                     -0.960066, -0.986271, 0.714691, 54.0254, 6.95848,
        //                     33.4512, 1.9396, 50.8459, 0.431952, 0.354129,
        //                     0.378542, 19.0648, 0.846372, 0.144715, 49.0447,
        //                     4.79769, 2.89637, 0.373219, 0.0996958});

        // Saved best FP values from run 20261209_ga_pred_sep_only_when_aligned
        // ()
        // FlockParameters fp({79.8928, 94.8388, 66.0588, 52.5699, 60.9599,
        //                     47.0274, 65.5725, 3.27464, 76.1546, 38.9328,
        //                     -0.406771, -0.334944, 0.341864, 81.8801,
        //                     0.906787, 47.1645, 1.11875, 53.355, 0.977509,
        //                     0.0428645, 0.44531, 17.5047, -0.868866, 0.549211,
        //                     44.4338, 67.422, 3.41148, 0.853488, 0.260836});
                
        // Saved best FP values from run 20261210_ga_pred_less_target_density
        // (Nice abstract motion, saved video, but not like a murmuration)
        // FlockParameters fp({68.7078, 90.9442, 55.0782, 46.7522, 67.9251,
        //                     29.8109, 77.8238, 3.70695, 52.6855, 7.40317,
        //                     -0.312771, 0.0146908, 0.436329, 69.1962, 3.68263,
        //                     40.1842, 1.31474, 70.3429, 0.170621, 0.324802,
        //                     0.0570018, 13.6656, -0.394226, 0.444984, 63.5401,
        //                     80.5899, 3.11969, 0.566017, 0.121898});
        
        // Saved best FP values from run 20261211_ga_pred_td_0.0015
        // ()
        // FlockParameters fp({66.73, 93.911, 62.4885, 55.7019, 66.1491, 49.9709,
        //                     13.9145, 2.11626, 23.6356, 8.24991, -0.323028,
        //                     -0.590274, 0.469693, 6.52342, 2.47771, 35.7125,
        //                     1.37815, 39.7683, 0.861045, 0.968628, 0.816954,
        //                     30.8908, 0.113022, 0.849148, 93.7658, 76.1535,
        //                     3.92843, 0.607831, 0.482997});
        
        // Saved best FP values from run 20261212_ga_pred_adj_centerMaxDist
        // (Good, non-boring motion, but basically a convoluted donut.)
        // FlockParameters fp({95.3816, 87.8488, 56.8968, 45.4682, 65.1395,
        //                     25.5884, 81.928, 4.04849, 89.6485, 8.89295,
        //                     -0.622659, -0.313289, 0.453982, 72.8575, 0.69983,
        //                     17.6337, 1.76242, 78.716, 0.655245, 0.0993204,
        //                     0.0441069, 13.2151, -0.217505, 0.174566, 35.3359,
        //                     8.19993, 3.54844, 0.075581, 0.425731});
        
        // Saved best FP values from run 20261213_ga_pred_add_manifold_obj
        // (Good. Looks organic and interesting. Perhaps a little too curvy.
        // Broad groups, less stringy lines, as manifold obj was intended.)
        // FlockParameters fp({49.4416, 95.8275, 95.8029, 67.5935, 70.5188,
        //                     13.1591, 54.6, 3.04848, 61.4131, 6.87777,
        //                     -0.17555, -0.622326, 0.499668, 49.3337, 5.08667,
        //                     13.5813, 1.92135, 60.6321, 0.186782, 0.219856,
        //                     0.888574, 17.3627, -0.246495, 0.208866, 26.3388,
        //                     11.085, 3.87692, 0.305222, 0.862879});
        
        // Saved best FP values from run 20261214_ga_pred_add_back_antidonut
        // (Nice break-up inot flocklets at the beginning, but seems to settle
        //  into a dense knot of donut/tube like rotation.)
        // FlockParameters fp({89.8428, 93.2915, 92.8777, 92.5668, 41.9192,
        //                     37.4888, 88.6178, 2.9371, 13.7569, 27.7625,
        //                     -0.18121, -0.9929, 0.3964, 85.2719, 8.91487,
        //                     12.252, 1.83186, 8.9986, 0.90754, 0.722309,
        //                     0.302286, 16.2068, -0.296842, 0.665739, 54.0923,
        //                     7.42104, 3.90137, 0.73794, 0.590263});
        
        // Saved best FP values from run 20261215_ga_pred_change_density
        // (Not bad, very inventive, but lots of snakes, no globs.)
        // FlockParameters fp({99.9064, 92.6898, 77.8941, 69.1954, 61.6441,
        //                     20.0677, 25.241, 2.65288, 24.1594, 41.8865,
        //                     -0.409912, -0.794474, 0.290775, 71.7361, 4.16755,
        //                     18.6281, 1.90853, 18.7114, 0.504379, 0.0403945,
        //                     0.525629, 11.3627, 0.323375, 0.384642, 27.2154,
        //                     8.74142, 3.75742, 0.799148, 0.0557174});
        
        // Saved best FP values from run 20261215_ga_pred_lo_0010_hi_0050
        // (Pretty good, a little clumpy.)
        // FlockParameters fp({79.294, 89.471, 69.0882, 59.3804, 64.3483,
        //                     13.8711, 94.7648, 2.83706, 13.1468, 75.1658,
        //                     -0.320443, -0.762162, 0.616513, 37.8516, 3.05825,
        //                     18.7829, 1.68297, 42.1566, 0.955733, 0.692868,
        //                     0.846656, 16.4705, -0.436245, 0.236636, 43.9569,
        //                     8.28781, 2.43434, 0.334978, 0.950776});
        
        // Saved best FP values from run 20261216_ga_pred_lo_0007_hi_0050
        // (Too dense in playback with 3000 bpf.)
        // FlockParameters fp({87.8465, 94.848, 62.804, 68.5307, 52.8142,
        //                     90.7169, 65.3998, 3.02873, 98.2098, 57.2701,
        //                     -0.379706, -0.847079, 0.625134, 34.3868, 5.99079,
        //                     12.7317, 1.65501, 25.0688, 0.692646, 0.97256,
        //                     0.749925, 12.034, -0.931091, 0.873936, 15.0504,
        //                     12.4697, 2.03617, 0.556505, 0.147501});

        // Saved best FP values from run 20261217_ga_pred_min_0004_max_0050
        // (Not bad. Curvy snakes. Interesting motion, not obviously a murm.)
        // FlockParameters fp({58.8482, 98.9658, 75.6244, 68.0414, 57.4843,
        //                     49.1941, 87.1886, 2.73042, 93.55, 84.1865,
        //                     -0.362897, -0.553974, 0.398485, 82.9586, 1.366,
        //                     12.547, 1.5591, 31.1905, 0.689712, 0.356748,
        //                     0.419601, 18.3039, 0.711524, 0.983022, 66.979,
        //                     6.67761, 3.25864, 0.940392, 0.295471});
        
        // Saved best FP values from run 20261218_ga_pred_min_00055_max_0050
        // (Good motion. Density settles to ~0.002. Not like a murmuration.)
        // FlockParameters fp({90.1374, 91.9624, 95.5483, 66.9122, 58.8425,
        //                     45.6352, 4.80602, 2.97233, 15.5269, 32.5419,
        //                     0.052072, -0.834191, 0.49495, 6.19301, 6.18387,
        //                     19.1943, 1.11564, 46.756, 0.643416, 0.799946,
        //                     0.445378, 12.4697, 0.392194, 0.432023, 84.2054,
        //                     9.69921, 3.42405, 0.29126, 0.290474});
        
        //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
        // TODO 20261218_ga_pred_new_curve_score with bigger flock
        
        // Saved best FP values from run 20261218_ga_pred_new_curve_score
        // ()
        FlockParameters fp({86.6068, 95.3546, 66.8306, 53.4013, 62.3015,
                            41.6807, 82.6117, 3.06935, 65.035, 92.9871,
                            -0.0488449, -0.844038, 0.552888, 11.706, 8.42344,
                            11.692, 1.08909, 94.2258, 0.289526, 0.691729,
                            0.949979, 11.046, 0.647316, 0.738416, 40.315,
                            5.37792, 2.33914, 0.494435, 0.502442});
        
        // TODO visualize_previous_results_mode
        //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

        
        EF::enable_multithreading = false;
        draw.setEnable(true);
        LP::Individual individual(GP::gaTreeFromFP(fp, fs), fs);
        //~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~
        // TODO 20261019 go into simPause before each GA playback
        // TODO 20261019 debug murmurations "init toward origin"
//        while (true) { GP::run_flock_simulation(&individual, 1); }
        while (true)
        {
            if (pauseBeforeVisualizePreviousFS) { draw.simPause() = true; }
            
            
            //~    ~    ~    ~    ~    ~    ~    ~    ~    ~    ~    ~    ~
            // TODO 20261019 debug murmurations "init toward origin"
//            draw.cameraMode() = 0;
            //~    ~    ~    ~    ~    ~    ~    ~    ~    ~    ~    ~    ~

            
            //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
            // TODO 20261224 skip think refactor
            int previous_skip_think = skip_think;
            if (predator_mode) { skip_think = 2; }
            //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~

            GP::run_flock_simulation(&individual, 1);

            //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
            // TODO 20261224 skip think refactor
            if (predator_mode) { skip_think = previous_skip_think; }
            //~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~~ ~~
        }
        //~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~
    }
    else
    {
        // To visualize a GpTree (source code) from a previous GP run.
        
        //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
        // TODO 20260118 add today's best.
        
//        // 20260110
//        std::string gp_source =
//        "Add3(LengthAdjust(Velocity(),  \
//                          18.4136,  \
//                          20.7732),  \
//             Add3(LengthAdjust(NeighborhoodOffset(-0.762564),  \
//                               19.7924,  \
//                               -0.688828),  \
//                  Add3(Scale3(Add3(LengthAdjust(NeighborhoodVelocityDiff(1.47306),  \
//                                                0.559172,  \
//                                                -2.23372),  \
//                                   Add3(LengthAdjust(NeighborhoodOffset(8.79137),  \
//                                                     2.62476,  \
//                                                     -0.899679),  \
//                                        Add3(Scale3(ObstacleCollisionNormal(0.408902),  \
//                                                    10.4109),  \
//                                             LengthAdjust(Velocity(),  \
//                                                          20.8701,  \
//                                                          4.28683)))),  \
//                              14.7764),  \
//                       LengthAdjust(NeighborhoodVelocityDiff(2.90797),  \
//                                    2.13027,  \
//                                    -1.23851))))";

//        // 20260117_gp_re-enable_alignment -- 20260118_gp_fewer_retry_tree_init
//        std::string gp_source =
//        "Add3(Div3(Add3(LengthAdjust(Div3(Scale3(Div3(LengthAdjust(NeighborhoodOffset(1.14937), \
//                                                                  13.0763, \
//                                                                  88.5217), \
//                                                     2.45265), \
//                                                1.91974), \
//                                         2.41891), \
//                                    26.7903, \
//                                    36.0278), \
//                       Velocity()), \
//                  3.37266), \
//             Add3(Sub3(Sub3(Sub3(NeighborhoodVelocityDiff(1.36538), \
//                                 LengthAdjust(Sub3(NeighborhoodVelocityDiff(1.28684), \
//                                                   LengthAdjust(Scale3(Div3(LengthAdjust(Velocity(), \
//                                                                                         20.1294, \
//                                                                                         51.9071), \
//                                                                            3.1816), \
//                                                                       5.22176), \
//                                                                11.1512, \
//                                                                29.2247)), \
//                                              2.54187, \
//                                              41.6189)), \
//                            Div3(Velocity(), \
//                                 5.7574)), \
//                       LengthAdjust(ObstacleCollisionNormal(0.903173), \
//                                    85.3268, \
//                                    -60.5663)), \
//                  LengthAdjust(Div3(LengthAdjust(ObstacleCollisionNormal(0.358852), \
//                                                 67.4465, \
//                                                 33.6657), \
//                                    4.3167), \
//                               18.6311, \
//                               74.6501)))";
  
//        // 20260118_gp_exponentiate
//        std::string gp_source = "Sub3(Sub3(Scale3(LengthAdjust(Scale3(Div3(ObstacleCollisionNormal(0.50754), 2.2431), 9.86361), 55.8529, 72.8472), 4.11306), LengthAdjust(Scale3(Sub3(Scale3(Scale3(Div3(Sub3(NeighborhoodVelocityDiff(1.29208), LengthAdjust(LengthAdjust(Velocity(), 20.1216, 83.6724), 60.3436, 21.1387)), 1.80084), 5.56177), 7.40495), LengthAdjust(Div3(Div3(NeighborhoodOffset(1.98051), 6.95959), 9.88759), 12.129, 58.0658)), 2.63974), 39.4009, 87.1055)), Div3(NeighborhoodOffset(1.64434), 9.09468))";

//        // 20260119_gp_only_expt_separation_2
//        std::string gp_source =
//        "Add3(Sub3(Add3(Scale3(NeighborhoodVelocityDiff(0.981347), \
//                              8.81377), \
//                       Add3(Sub3(Sub3(Add3(LengthAdjust(LengthAdjust(Velocity(), \
//                                                                     8.11177, \
//                                                                     -11.4987), \
//                                                        24.0162, \
//                                                        -49.1329), \
//                                           Add3(Sub3(LengthAdjust(LengthAdjust(Velocity(), \
//                                                                               20.9619, \
//                                                                               -17.6903), \
//                                                                  26.7431, \
//                                                                  -92.4291), \
//                                                     Scale3(LengthAdjust(ObstacleCollisionNormal(0.617278), \
//                                                                         7.00654, \
//                                                                         -43.2003), \
//                                                            9.15498)), \
//                                                NeighborhoodVelocityDiff(1.11207))), \
//                                      LengthAdjust(NeighborhoodOffset(1.34865), \
//                                                   29.0255, \
//                                                   0.912394)), \
//                                 LengthAdjust(NeighborhoodOffset(1.26283), \
//                                              40.5006, \
//                                              24.6023)), \
//                            NeighborhoodVelocityDiff(1.05209))), \
//                  LengthAdjust(NeighborhoodOffset(0.957626), \
//                               13.7668, \
//                               -3.53544)), \
//             Scale3(NeighborhoodOffset(1.00308), \
//                    4.01942))";

//        // 20260122_gp_genericTreeMaker
//        std::string gp_source =
//        "Add3(Add3(Add3(NeighborhoodOffset(1.47095), \
//                       Sub3(Add3(Add3(NeighborhoodOffset(1.33325), \
//                                      Sub3(Add3(NeighborhoodOffset(1.09238), \
//                                                Sub3(Add3(Add3(NeighborhoodVelocityDiff(1.33661), \
//                                                               Sub3(Velocity(), \
//                                                                    LengthAdjust(Velocity(), \
//                                                                                 19.4879, \
//                                                                                 -59.8654))), \
//                                                          Div3(Add3(Add3(NeighborhoodOffset(1.73836), \
//                                                                         NeighborhoodOffset(1.6515)), \
//                                                                    ObstacleCollisionNormal(0.442421)), \
//                                                               5.64864)), \
//                                                     LengthAdjust(Velocity(), \
//                                                                  16.7502, \
//                                                                  -70.9157))), \
//                                           LengthAdjust(Velocity(), \
//                                                        28.3767, \
//                                                        -52.804))), \
//                                 NeighborhoodVelocityDiff(1.20695)), \
//                            LengthAdjust(NeighborhoodOffset(1.68827), \
//                                         28.4728, \
//                                         14.4578))), \
//                  NeighborhoodVelocityDiff(1.27099)), \
//             Scale3(LengthAdjust(ObstacleCollisionNormal(0.640166), \
//                                 77.5608, \
//                                 27.6224), \
//                    9.66235))";
        
//        // 20260128_gp_sep_score_exp_1.5_to_1
//        std::string gp_source =
//        "Add3(Add3(Div3(NeighborhoodVelocityDiff(0.518534), \
//                        0.526287), \
//                   Sub3(Add3(Div3(Sub3(NeighborhoodVelocityDiff(0.648968), \
//                                       LengthAdjust(Div3(Scale3(Velocity(), \
//                                                                9.62188), \
//                                                         2.45326), \
//                                                    81.183, \
//                                                    -79.8588)), \
//                                  1.99148), \
//                             LengthAdjust(ObstacleCollisionNormal(0.552556), \
//                                          49.129, \
//                                          77.7599)), \
//                        LengthAdjust(NeighborhoodOffset(1.83964), \
//                                     9.50483, \
//                                     20.1819))), \
//              Add3(NeighborhoodVelocityDiff(1.54523), \
//                   Add3(Add3(Add3(NeighborhoodVelocityDiff(1.48169), \
//                                  Add3(Add3(Add3(LengthAdjust(ObstacleCollisionNormal(0.708356), \
//                                                              84.1532, \
//                                                              79.3612), \
//                                                 NeighborhoodOffset(1.44192)), \
//                                            NeighborhoodOffset(1.93117)), \
//                                       NeighborhoodOffset(0.628169))), \
//                             NeighborhoodOffset(1.84771)), \
//                        NeighborhoodOffset(0.615739))))";

        // 20260130_gp_wip_hoist_2
        std::string gp_source =
        "Add3(LengthAdjust(ObstacleCollisionNormal(0.760695), \
                           5.93495, \
                           76.8379), \
              Div3(Add3(LengthAdjust(ObstacleCollisionNormal(0.834561), \
                                     11.8691, \
                                     97.3668), \
                        Div3(Sub3(NeighborhoodOffset(0.737614), \
                                  Add3(ObstacleCollisionNormal(0.867631), \
                                       Sub3(ObstacleCollisionNormal(0.747136), \
                                            Add3(Sub3(Scale3(NeighborhoodVelocityDiff(1.90785), \
                                                             5.1093), \
                                                      LengthAdjust(Div3(Div3(NeighborhoodOffset(1.74604), \
                                                                             2.63401), \
                                                                        7.60497), \
                                                                   92.7019, \
                                                                   13.9075)), \
                                                 LengthAdjust(Sub3(ObstacleCollisionNormal(0.752927), \
                                                                   Velocity()), \
                                                              19.7722, \
                                                              -58.0037))))), \
                             1.52315)), \
                   0.767777))";
        
        LP::GpTree tree = fs.compile(gp_source);
        LP::Individual individual(tree, fs);
        EF::enable_multithreading = false;
        draw.setEnable(true);

        //~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~
        // TODO 20260625 annotation selected boid's steerTowardCentroid()
        while (true)
        {
            if (pauseBeforeVisualizePreviousFS) { draw.simPause() = true; }
            GP::run_flock_simulation(&individual, 1);
        }
        //~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~  ~
    }
}


// Inject hand-written "approximate solution" code into population, for testing.
void injectHandWrittenCodeIntoPopulation(LP::FunctionSet& fs,
                                         LP::Population* population)
{

    // std::string hand_written_gp_source =
    // "Add3(LengthAdjust(NeighborhoodVelocityDiff(1.2), 0,  8),  \
    //       Add3(LengthAdjust(NeighborhoodOffset(1.2), 6,   7),  \
    //            Add3(Scale3(ObstacleCollisionNormal(1),   10),  \
    //                 LengthAdjust(Velocity(), 20,          9))))";

    // 20260108
    std::string hand_written_gp_source =
    "Add3(LengthAdjust(NeighborhoodVelocityDiff(1.2), 0,  3),  \
          Add3(LengthAdjust(NeighborhoodOffset(1.2), 6,   2),  \
               Add3(Scale3(ObstacleCollisionNormal(1),   10),  \
                    LengthAdjust(Velocity(), 20,          1))))";

    LP::GpTree compiled_tree = fs.compile(hand_written_gp_source);
    auto inject = [&](LP::Individual* individual)
    {
        if (EF::RS().randomBool(0.33))
        {
            LP::GpTree tree = compiled_tree;
            tree.mutate();
            individual->setTree(tree);
        }
    };
    population->applyToAllIndividuals(inject);
}


// Run unit tests in all modules
void unit_test()
{
    checkCompatibilityFpVsGpFunc();  // First call for ordering error messages.
    util::unit_test();
    Vec3::unit_test();
    LocalSpace::unit_test();
    shape::unit_test();
    Obstacle::unit_test();
    Agent::unit_test();
    Boid::unit_test();
    Flock::unit_test();
    LazyPredator::unit_test();
    Draw::unit_test();
    FlockParameters::unit_test();
    std::cout << "All unit tests OK." << std::endl;
}

}  // end of namespace EvoFlock

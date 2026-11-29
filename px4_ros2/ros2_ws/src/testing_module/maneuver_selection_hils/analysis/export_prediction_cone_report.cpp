// Offline report example: calls production sources, never a ROS runtime target.
// Inputs below are illustrative, not measurements from a SILS bag.
#include <collision_avoidance/selection/ManeuverCombinationEvaluator.hpp>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
using namespace collision_avoidance::estimation;
using namespace collision_avoidance::selection;

int main(int argc, char **argv) {
    if (argc != 2) return 2;
    PredictParams params;
    params.tau_phi = 0.5; // archived 200 s experiment's setting
    TrajectoryPredict predictor(params);
    const auto table = makeLevelTurnCandidateTable(20., 100.);
    TrajectoryIntentSender sender(predictor, table);
    TrajectoryIntentReceiver receiver(predictor);
    TrajectoryUncertainty uncertainty;
    std::array<std::array<ReceivedTrajectoryIntent, 7>, 2> intents{};
    std::array<std::array<PredictionMeanTrajectory, 7>, 2> raw{};
    std::array<std::array<TrajectoryIntentPacket, 7>, 2> packets{};
    for (int aircraft = 0; aircraft < 2; ++aircraft) {
        EstimatorTrajectoryBelief belief{};
        belief.attitude_q = {1., 0., 0., 0.};
        belief.position_ned = aircraft == 0
            ? std::array<double,3>{0.,0.,-100.}
            : std::array<double,3>{120.,30.,-100.};
        belief.velocity_ned = {aircraft == 0 ? 20. : -20.,0.,0.};
        const double angle_variance = std::pow(2.*M_PI/180.,2);
        const std::array<double,9> variance{
            angle_variance, angle_variance, angle_variance,
            .25,.25,.25, 1.,1.,1.};
        for (int k=0;k<9;++k) belief.covariance[k*9+k]=variance[k];
        PredictState state{};
        PredictStateCovariance covariance{};
        if (!uncertainty.initializeFromEstimatorBelief(belief,state,covariance))
            throw std::runtime_error("EKF initialization failed");
        for (int candidate=0;candidate<7;++candidate) {
            auto &packet = packets[aircraft][candidate];
            if (!sender.buildForSelectedCandidate(10000000,candidate,state,covariance,packet,40)
                || !receiver.receive(packet,intents[aircraft][candidate]))
                throw std::runtime_error("intent pipeline failed");
            predictor.predict(state,table.inputs[candidate],.1,raw[aircraft][candidate]);
        }
    }
    ManeuverCombinationEvaluatorParams evaluation_params;
    evaluation_params.ownship_half_wingspan_m=.75; // explicit illustrative geometry
    evaluation_params.threat_half_wingspan_m=.75;
    ManeuverCombinationEvaluator evaluator(evaluation_params);
    std::ofstream out(argv[1]);
    out << std::setprecision(16)
        << "{\"kind\":\"illustrative inputs; production C++ modules; not SILS validation\","
        << "\"roll_deg\":[-50,-30,-15,0,15,30,50],\"dt\":0.1,\"tau_phi\":0.5,"
        << "\"chi2\":7.814727903251179,\"dsd\":10,\"size\":1.5,\"b_comm\":0,"
        << "\"initial_ekf_std\":{\"attitude_deg\":2,\"velocity_mps\":0.5,\"position_m\":1},"
        << "\"trajectories\":[";
    for(int a=0;a<2;++a) for(int c=0;c<7;++c) {
        if(a || c) out << ',';
        out << "{\"aircraft\":"<<a<<",\"candidate\":"<<c;
        const auto &compressed = packets[a][c].compressed_mean;
        const auto write_vector = [&out](const Vec3 &v) {
            out << '[' << v.x << ',' << v.y << ',' << v.z << ']';
        };
        out << ",\"key_positions_ned\":[";
        write_vector(compressed.pos_t0); out << ',';
        write_vector(compressed.pos_t15); out << ',';
        write_vector(compressed.pos_t30); out << ',';
        write_vector(compressed.pos_t45);
        out << "],\"key_velocities_ned\":[";
        write_vector(compressed.vel_t0); out << ',';
        write_vector(compressed.vel_t45);
        out << "],\"samples\":[";
        for(int k=0;k<46;++k) {
            if(k) out << ',';
            const auto &s=intents[a][c].cone[k];
            const auto &r=raw[a][c][k];
            out << "{\"t\":"<<s.time_offset_s<<",\"p\":["
                <<s.mean.p_n<<','<<s.mean.p_e<<','<<s.mean.h<<"],\"raw_p\":["
                <<r.p_n<<','<<r.p_e<<','<<r.h<<"],\"P_ned\":[";
            for(int j=0;j<9;++j) {if(j) out<<','; out<<s.position_covariance_ned[j];}
            out << "]}";
        }
        out << "]}";
    }
    out << "],\"pairs\":[";
    for(int a=0;a<7;++a) for(int b=0;b<7;++b) {
        CombinationEvaluation result{};
        if(!evaluator.evaluatePair(10000000,intents[0][a],intents[1][b],result))
            throw std::runtime_error("pair evaluation failed");
        if(a||b)out<<',';
        out<<"{\"a\":"<<a<<",\"b\":"<<b<<",\"t_pmr\":"<<result.pmr_time_offset_s
           <<",\"pmr\":"<<result.pmr_m<<",\"u95\":"<<result.uncertainty_margin_95_m
           <<",\"masd\":"<<result.masd_m<<",\"ad\":"<<result.ad_m<<'}';
    }
    out<<"]}\n";
    return out.good()?0:1;
}

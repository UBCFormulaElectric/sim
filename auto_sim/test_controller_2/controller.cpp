#include "controller.hpp"

#ifdef NDEBUG
#undef NDEBUG
#endif

#include <autodiff/forward/dual.hpp>
#include <autodiff/forward/real.hpp>
#include <autodiff/forward/real/eigen.hpp>
#include <proxsuite/proxqp/dense/dense.hpp>
#include <proxsuite/proxqp/sparse/sparse.hpp>
#include <unsupported/Eigen/MatrixFunctions>

#include <algorithm>
#include <cassert>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <optional>

#include "path.hpp"
#include "vehicle_model.hpp"

using namespace proxsuite::proxqp;

namespace {
Parameters p;

// dimensions
constexpr isize state_dims = vehicle_model::state_dims; // state dimensions (x,y,v_x,v_y,psi,r,theta)
constexpr isize control_dims = vehicle_model::control_dims; // control dimensions (a_x,r_dot,delta,v_theta)
constexpr isize dims = state_dims + control_dims;

template <typename T>
using StateVec = Eigen::Matrix<T, state_dims, 1>;
template <typename T>
using ControlVec = Eigen::Matrix<T, control_dims, 1>;

// dimensions
constexpr isize n = T * dims;
constexpr isize n_eq = T * state_dims; // model over the state variables
constexpr isize n_ineq = T * control_dims; // only have constraints over the control inputs
struct MPCState {
    double x;
    double y;
    double v_x;
    double v_y;
    double psi;
    double r;
    double theta;
    // theta is the vehicle's progress along the center line, i.e. the projection of (x, y) onto it
    static MPCState from(const VehicleState& state, const double theta) {
        return MPCState {
            .x = state.x,
            .y = state.y,
            .v_x = state.v_x,
            .v_y = state.v_y,
            .psi = state.psi,
            .r = state.r,
            .theta = theta,
        };
    }
    [[nodiscard]] StateVec<double> into() const {
        return { x, y, v_x, v_y, psi, r, theta };
    }
};
static_assert(sizeof(MPCState) == state_dims * sizeof(double), "MPCState size mismatch");
// struct MPCControl {
//     double a_x;
//     double r_dot;
//     double delta;
//     double v_theta;
// };
// static_assert(sizeof(MPCControl) == control_dims * sizeof(double), "MPCControl size mismatch");
// struct MPCParams {
//     double x;
//     double y;
//     double v_x;
//     double v_y;
//     double psi;
//     double r;
//     double theta;
//     double a_x;
//     double r_dot;
//     double delta;
//     double v_theta;

//     MPCParams() = default;
//     MPCParams(const MPCState& s, const MPCControl& c)
//         : x(s.x), y(s.y), v_x(s.v_x), v_y(s.v_y), psi(s.psi), r(s.r), theta(s.theta), a_x(c.a_x), r_dot(c.r_dot), delta(c.delta), v_theta(c.v_theta) { }
// };
// static_assert(sizeof(MPCParams) == dims * sizeof(double), "MPCParams size mismatch");

// matrices
sparse::SparseMat<double, isize>
    H(n, n), A(n_eq, n), C(n_ineq, n);
dense::Vec<double> g(n), b(n_eq), lower(n_ineq), upper(n_ineq);
std::optional<sparse::QP<double, isize>> qp_optional = std::nullopt;

Eigen::Matrix2<autodiff::dual2nd> RR(const autodiff::dual2nd& theta) {
    const Eigen::Vector2<autodiff::dual2nd> l_prime = spline_t_prime(theta);
    return (Eigen::Matrix2<autodiff::dual2nd>() << l_prime[0], -l_prime[1], l_prime[1], l_prime[0]).finished();
}

// note that this is a clever way of calculating w_1 * contour_cost(t)^2 + w_2 * projection_cost
Eigen::Matrix2<autodiff::dual2nd> gamma(const autodiff::dual2nd& theta) {
    const Eigen::Matrix2<autodiff::dual2nd> W { { p.w_1, 0 }, { 0, p.w_2 } };
    const Eigen::Matrix2<autodiff::dual2nd> RR_theta = RR(theta);
    // RR's columns are the tangent and normal, so RR^T e = (lag, contouring) error. the cost is e^T RR W RR^T e
    // (RR^T W RR would rotate e the wrong way, swapping w_1 and w_2 on diagonal stretches of track)
    return 1 / spline_t_prime(theta).squaredNorm() * RR_theta * W * RR_theta.transpose();
}
autodiff::dual2nd cost(const StateVec<autodiff::dual2nd>& state) {
    const autodiff::dual2nd& theta = state(6);
    const Eigen::Vector2<autodiff::dual2nd> l_minus_x = spline_t(theta) - Eigen::Vector2<autodiff::dual2nd>(state(0), state(1));
    // the progress reward (w_3) is applied to the final step only, in compute()
    return autodiff::dual2nd(l_minus_x.transpose() * gamma(theta) * l_minus_x);
}

// the model the MPC plans with: the full dynamics, blended into a kinematic bicycle at low speed whose v_y and r settle
// over one planning step
template <typename S>
StateVec<S> mpc_model(const StateVec<S>& x, const ControlVec<S>& u) {
    return vehicle_model::xi_prime_blended<S>(x, u, p.deltaT_s);
}

// integrate the MPC's model over one step from x with u held (RK4). the substeps keep it stable for the fast lateral
// tire dynamics, whose time constant is ~10 ms just above the kinematic blend
StateVec<double> rollout_step(const StateVec<double>& x, const ControlVec<double>& u) {
    constexpr int substeps = 10;
    const double h = p.deltaT_s / substeps;
    StateVec<double> out = x;
    for (int k = 0; k < substeps; k++) {
        const StateVec<double> k1 = mpc_model<double>(out, u);
        const StateVec<double> k2 = mpc_model<double>(out + h / 2 * k1, u);
        const StateVec<double> k3 = mpc_model<double>(out + h / 2 * k2, u);
        const StateVec<double> k4 = mpc_model<double>(out + h * k3, u);
        out += h / 6 * (k1 + 2 * k2 + 2 * k3 + k4);
    }
    return out;
}

// the seed when there is no usable previous solution: a slow, straight trajectory forward from x0 (speed up to
// SEED_SPEED_MPS, or keep the speed the car already has, with the steering centered), rolled out through the model so
// the seed's states are the ones its controls actually produce. holding x0 across the horizon instead (with zero
// controls) asks the linearization for states the controls don't produce as soon as the car is moving, and gives theta
// no progress to linearize the contouring cost around
constexpr double SEED_SPEED_MPS = 1.0;
Eigen::Matrix<double, T * dims, 1> slow_forward_seed(const StateVec<double>& x0) {
    Eigen::Matrix<double, T * dims, 1> seed;
    const double v_target = std::max(x0(2), SEED_SPEED_MPS);
    StateVec<double> x = x0;
    for (isize i = 0; i < T; i++) {
        const ControlVec<double> u {
            std::clamp((v_target - x(2)) / p.deltaT_s, p.A_X_MIN, p.A_X_MAX),
            0.0,
            std::clamp(0.0, p.DELTA_MIN, p.DELTA_MAX),
            std::clamp(x(2), p.V_THETA_MIN, p.V_THETA_MAX), // driving straight along the center line it starts on
        };
        seed.segment<dims>(i * dims) << x, u;
        x = rollout_step(x, u);
    }
    return seed;
}

// the previous solution is thrown away (and the seed rebuilt like on the first call) when the car is further than this
// from where that solution says it is now. while the car drives the plan it stays within centimeters of it, so this only
// happens when something else moved it: manual control before autosteer is turned on, a disturbance, a spin
constexpr double RESEED_DISTANCE_M = 1.0;

bool first_call = true;
bool failed = false;
double applied_delta = 0; // the steering of the last returned control, which the car holds until the next one
}


void init(const std::optional<Parameters> pp) {
    if (pp.has_value()) {
        p = pp.value();
    }
    first_call = true;
    applied_delta = 0;

    // initialize the H, A, C matrices (memory wise I imagine)
    sparse::SparseMat<bool, isize> H_mask(n, n), A_mask(n_eq, n), C_mask(n_ineq, n);

    {
        std::vector<Eigen::Triplet<bool>> H_triplet;
        for (isize t = 0; t < T; t++) {
            for (isize i = 0; i < state_dims; i++) {
                for (isize j = 0; j < state_dims; j++) {
                    H_triplet.emplace_back(dims * t + i, dims * t + j, true);
                }
            }
            for (isize i = 0; i < control_dims; i++) {
                H_triplet.emplace_back(dims * t + state_dims + i, dims * t + state_dims + i, true);
            }
            if (t > 0) {
                // steering rate cost couples delta_t with delta_{t-1}
                const isize d = state_dims + 2;
                H_triplet.emplace_back(dims * t + d, dims * (t - 1) + d, true);
                H_triplet.emplace_back(dims * (t - 1) + d, dims * t + d, true);
            }
        }
        H_mask.setFromTriplets(H_triplet.begin(), H_triplet.end());
    }
    {
        std::vector<Eigen::Triplet<bool>> A_triplet;
        for (isize t = 0; t < T; t++) {
            if (t > 0) {
                for (isize i = 0; i < state_dims; i++) {
                    for (isize j = 0; j < dims; j++) {
                        A_triplet.emplace_back(state_dims * t + i, dims * (t - 1) + j, true);
                    }
                }
            }
            for (isize i = 0; i < state_dims; i++) {
                A_triplet.emplace_back(state_dims * t + i, dims * t + i, true);
            }
        }
        A_mask.setFromTriplets(A_triplet.begin(), A_triplet.end());
    }
    {
        std::vector<Eigen::Triplet<bool>> C_triplet;
        for (isize t = 0; t < T; t++) {
            for (isize i = 0; i < control_dims; i++) {
                C_triplet.emplace_back(control_dims * t + i, dims * t + state_dims + i, true);
            }
        }
        C_mask.setFromTriplets(C_triplet.begin(), C_triplet.end());
    }

    qp_optional = std::make_optional<sparse::QP<double, isize>>(H_mask, A_mask, C_mask);
    qp_optional->settings.max_iter = 200;
    qp_optional->settings.max_iter_in = 100;
    qp_optional->settings.initial_guess = InitialGuessStatus::WARM_START_WITH_PREVIOUS_RESULT;

    H = H_mask.cast<double>();
    A = A_mask.cast<double>();
    C = C_mask.cast<double>();
    // the control cost is constant, so it only needs to be set once (compute() only overwrites the state blocks)
    const ControlVec<double> w_u { p.w_a_x, p.w_r_dot, p.w_delta, p.w_v_theta };
    for (isize t = 0; t < T; t++) {
        for (isize i = 0; i < control_dims; i++) {
            H.coeffRef(dims * t + state_dims + i, dims * t + state_dims + i) = w_u(i);
        }
    }
    g.setZero();
    b.setZero();
    // (a_x, r_dot, delta, v_theta) bounds, repeated for every step
    lower = ControlVec<double> { p.A_X_MIN, p.R_DOT_MIN, p.DELTA_MIN, p.V_THETA_MIN }.replicate<T, 1>();
    upper = ControlVec<double> { p.A_X_MAX, p.R_DOT_MAX, p.DELTA_MAX, p.V_THETA_MAX }.replicate<T, 1>();
    // TODO constraints for tire grip limits

    // populate the identity matrices inside of A
    for (isize t = 1; t < T; t++) {
        for (isize i = 0; i < state_dims; i++) {
            A.coeffRef(state_dims * t + i, dims * t + i) = -1;
        }
    }

    failed = false;
}

static Eigen::Matrix<double, T * dims, 1> last_result;
std::optional<sparse::Vec<double>> compute(const VehicleState& ve, const double dt_s) {
    if(failed) {
        return std::nullopt;
    }
    assert(qp_optional.has_value());
    sparse::QP<double, isize>& qp = qp_optional.value();

    bool reseed = first_call;
    if (not first_call) {
        // the previous solution started dt_s ago, so shift it forward in time to line it up with the current state.
        // steps are linearly interpolated, and the final step is held past the end of the previous horizon
        const Eigen::Matrix<double, T * dims, 1> prev = last_result;
        for (isize i = 0; i < T; i++) {
            const double s = std::min(static_cast<double>(i) + std::max(dt_s, 0.0) / p.deltaT_s, static_cast<double>(T - 1));
            const isize k = std::min(static_cast<isize>(s), T - 2);
            const double frac = s - static_cast<double>(k);
            last_result.segment<dims>(i * dims) = (1 - frac) * prev.segment<dims>(k * dims) + frac * prev.segment<dims>((k + 1) * dims);
        }
        // the shift assumes the car drove the plan. if it didn't (e.g. it sat in manual control while sim time ran, so
        // the shifted plan has it 20 m further along), the plan's theta seeds the projection onto the wrong part of the
        // track and its controls belong to a different state, so start over from the measured state instead
        const double miss_m = (last_result.segment<2>(0) - Eigen::Vector2d(ve.x, ve.y)).norm();
        if (miss_m > RESEED_DISTANCE_M) {
            std::cerr << "MPC: car is " << miss_m << " m from its plan, reseeding" << std::endl;
            reseed = true;
        }
    }

    double theta = 0;
    if (reseed) {
        // there is nothing (trustworthy) to seed the projection with, so use the robust (but slow) global search
        theta = project(ve.x, ve.y);
    } else {
        // the shifted previous solution's progress at the current time is a good seed for the fast local search.
        // project() returns theta within a single lap, but theta keeps growing past the end of the center line, so unwrap
        // the projection onto the lap closest to the previous solution to keep the warm start consistent across the seam
        const double theta_prev = last_result(6);
        const double theta_prev_wrapped = theta_prev - center_line_length * std::floor(theta_prev / center_line_length);
        theta = theta_prev + std::remainder(project(ve.x, ve.y, theta_prev_wrapped) - theta_prev_wrapped, center_line_length);
    }

    // populuate b vector with vehicle state
    const StateVec<double> ve_m = MPCState::from(ve, theta).into();
    b.segment(0, state_dims) = ve_m;

    if (reseed) {
        // there is no previous solution to linearize around, so linearize around driving slowly forward
        last_result = slow_forward_seed(ve_m);
    } else {
        // the shifted plan assumes the car drove it for dt_s, which is only true while the controls are applied (not in
        // manual control, or with the sim paused, or after a disturbance). linearizing around states the car is not in
        // makes the QP wrong (the trust region even pulls the steering towards them), so re-roll the shifted controls
        // through the model from the measured state. while the car follows the plan this changes little
        last_result.segment<state_dims>(0) = ve_m;
        for (isize i = 1; i < T; i++) {
            last_result.segment<state_dims>(i * dims) = rollout_step(
                last_result.segment<state_dims>((i - 1) * dims), last_result.segment<control_dims>((i - 1) * dims + state_dims));
        }
    }

    for (isize i = 0; i < T; i++) {
        // linearize around the (time shifted) previous solution
        StateVec<double> x_i = last_result.segment<state_dims>(i * dims);

        // gauss-newton model of the contouring cost e^T Gamma e, with e = l(theta) - (x, y): linearize the error around
        // x_i, e ~ e_i + J dx with J = [-I, 0, 0, 0, 0, l'(theta)] (Gamma held fixed), and square that. this gives the
        // hessian 2 J^T Gamma J and gradient 2 J^T Gamma e_i. it drops the terms proportional to e times the track
        // curvature (and Gamma'(theta)), which make the exact hessian indefinite once the plan is further off the line
        // than the corner radius. unlike projecting the exact hessian onto the PSD cone, this keeps the theta-theta
        // curvature at 2 w_1 |l'|^2 > 0, so theta stays tied to the car's position instead of running away along the track.
        // proxsuite minimizes 1/2 x^T H x + g^T x, so the hessian goes in directly (no extra factor of 1/2)
        Eigen::Matrix<double, state_dims, state_dims> P_i;
        StateVec<double> grad_f;
        {
            const autodiff::dual2nd theta_i = x_i(6);
            const Eigen::Vector2d l_prime = spline_t_prime(theta_i).cast<double>();
            const Eigen::Vector2d e_i = spline_t(theta_i).cast<double>() - x_i.head<2>();
            const Eigen::Matrix2d Gamma = gamma(theta_i).cast<double>();
            Eigen::Matrix<double, 2, state_dims> J = Eigen::Matrix<double, 2, state_dims>::Zero();
            J.block<2, 2>(0, 0) = -Eigen::Matrix2d::Identity();
            J.col(6) = l_prime;
            P_i = 2 * J.transpose() * Gamma * J;
            grad_f = 2 * J.transpose() * Gamma * e_i;
        }
        // keep the model's gradient at x_i equal to grad_f
        const StateVec<double> q_i = grad_f - P_i * x_i;

        for (isize j = 0; j < state_dims; j++) {
            for (isize k = 0; k < state_dims; k++) {
                H.coeffRef(i * dims + j, i * dims + k) = P_i(j, k);
            }
        }
        g.segment<state_dims>(i * dims) = q_i;

        if (i < 1) {
            continue;
        }

        // populate A, b with the step i-1 -> i dynamics, so linearize around the previous solution at step i-1
        const StateVec<double> x_prev = last_result.segment<state_dims>((i - 1) * dims);
        const ControlVec<double> u_prev = last_result.segment<control_dims>((i - 1) * dims + state_dims);
        StateVec<autodiff::dual> x_prev_dual = x_prev.cast<autodiff::dual>();
        ControlVec<autodiff::dual> u_prev_dual = u_prev.cast<autodiff::dual>();

        StateVec<autodiff::dual> xi_prime_at;
        const Eigen::Matrix<double, state_dims, state_dims> A_c = autodiff::jacobian(mpc_model<autodiff::dual>, autodiff::wrt(x_prev_dual), autodiff::at(x_prev_dual, u_prev_dual), xi_prime_at);
        const Eigen::Matrix<double, state_dims, control_dims> B_c = autodiff::jacobian(mpc_model<autodiff::dual>, autodiff::wrt(u_prev_dual), autodiff::at(x_prev_dual, u_prev_dual), xi_prime_at);
        const StateVec<double> g = mpc_model<autodiff::dual>(x_prev_dual, u_prev_dual).cast<double>() - A_c * x_prev - B_c * u_prev;

        static constexpr isize ee_s = state_dims + control_dims + 1;
        // must be explicitly zeroed (Eigen's {} leaves it uninitialized): the bottom rows have to be 0 for exp() to give the ZOH discretization
        Eigen::Matrix<double, ee_s, ee_s> ee = Eigen::Matrix<double, ee_s, ee_s>::Zero();
        // populate ee with [A_c B_c g] in the top rows
        ee.block<state_dims, state_dims>(0, 0) = A_c;
        ee.block<state_dims, control_dims>(0, state_dims) = B_c;
        ee.block<state_dims, 1>(0, dims) = g;
        ee *= p.deltaT_s;
        ee = ee.exp();

        // populate the A matrix with ee
        for (isize j = 0; j < state_dims; j++) {
            for (isize k = 0; k < state_dims + control_dims; k++) {
                A.coeffRef(i * state_dims + j, (i - 1) * dims + k) = ee(j, k);
            }
        }

        // populate the b vector with ee
        b.segment<state_dims>(i * state_dims) = -ee.block<state_dims, 1>(0, dims);
    }

    // trust region on the steering: add w_prox/2 * (delta_i - delta_bar_i)^2 to every step, where delta_bar_i is the
    // steering the dynamics above were linearized around. the other controls enter the dynamics linearly, so their
    // linearization is exact and damping them only stops the plan from speeding up.
    // H and g persist between calls, so assign rather than accumulate
    constexpr isize delta_index = state_dims + 2;
    for (isize i = 0; i < T; i++) {
        // the steering rate terms (delta_i - delta_{i-1})^2: delta_0 is paired with the held steering, the last step
        // only with the one before it
        const double rate_terms = i < T - 1 ? 2 : 1;
        H.coeffRef(i * dims + delta_index, i * dims + delta_index) = p.w_delta + p.w_prox + rate_terms * p.w_delta_rate;
        g(i * dims + delta_index) = -p.w_prox * last_result(i * dims + delta_index);
        if (i > 0) {
            H.coeffRef(i * dims + delta_index, (i - 1) * dims + delta_index) = -p.w_delta_rate;
            H.coeffRef((i - 1) * dims + delta_index, i * dims + delta_index) = -p.w_delta_rate;
        }
    }
    g(delta_index) -= p.w_delta_rate * applied_delta;

    // reward the progress made by the end of the horizon. rewarding theta at every step instead counts early progress
    // once per remaining step, which makes the pull towards speed grow with T^2 while the tracking costs only grow with T
    g.coeffRef((T - 1) * dims + 6) -= p.w_3;

    // populate H, g, A, b
    qp.update(H, g, A, b, C, lower, upper);
    // solve
    qp.solve();
    if (qp.results.info.status != QPSolverOutput::PROXQP_SOLVED) {
        // keep the previous seed rather than linearizing the next call around a bad solution
        std::cerr << "MPC QP did not converge: status " << static_cast<int>(qp.results.info.status)
                  << " after " << qp.results.info.iter << " iterations" << std::endl;
        failed = true;
        // the failed iterate can be far outside the bounds (seen: a_x = 609), so never hand it to the car
        first_call = false;
        return std::nullopt;
    } else {
        // use qp.results.x to seed the next iteration
        last_result = qp.results.x.segment(0, T * dims);
        applied_delta = qp.results.x(delta_index);
    }

    first_call = false;

    return qp.results.x;
}

ControlOutput get_control(const sparse::Vec<double>& trajectory_control) {
    return ControlOutput {
        trajectory_control[state_dims], // u_1[0] = a_x_1
        trajectory_control[state_dims + 1], // u_1[1] = r_dot_1
        trajectory_control[state_dims + 2], // u_1[2] = delta_1
    };
}

std::array<VehicleState, T> get_trajectory(const sparse::Vec<double>& trajectory_control) {
    std::array<VehicleState, T> out;
    for (isize i = 0; i < T; i++) {
        // VehicleState is (x, y, psi, v_x, v_y, r) but the MPC state is (x, y, v_x, v_y, psi, r, theta)
        out[i] = VehicleState {
            trajectory_control[i * dims],
            trajectory_control[i * dims + 1],
            trajectory_control[i * dims + 4],
            trajectory_control[i * dims + 2],
            trajectory_control[i * dims + 3],
            trajectory_control[i * dims + 5],
        };
    }
    return out;
}


void write_matrices_to_file(const std::string& path) {
    // write the per-step blocks of the QP to path: the cost H_i, g_i of step i and the dynamics A_i, b_i that map step
    // i-1 to step i (for i = 0, A_i is the identity on the initial state and b_0 is the current state)
    std::ofstream out(path, std::ios::app);
    if (not out) {
        std::cerr << "write_matrices_to_file: could not open " << path << std::endl;
        return;
    }
    // StreamPrecision makes Eigen use the stream's scientific, 2 decimal place formatting
    const Eigen::IOFormat fmt(Eigen::StreamPrecision, 0, ", ", "\n", "[", "]");
    out << std::scientific << std::setprecision(4);
    static int dump_count = 0;
    out << "===== dump " << dump_count++ << " =====\n";
    for (isize i = 0; i < T; i++) {
        const Eigen::Matrix<double, state_dims, state_dims> H_i = H.block(i * dims, i * dims, state_dims, state_dims);
        out << "H_" << i << " =\n" << H_i.format(fmt) << "\n";
        out << "g_" << i << " =\n" << g.segment<state_dims>(i * dims).transpose().format(fmt) << "\n";
        // if (i > 0) {
        //     const Eigen::Matrix<double, state_dims, dims> A_i = A.block(i * state_dims, (i - 1) * dims, state_dims, dims);
        //     out << "A_" << i << " =\n" << A_i.format(fmt) << "\n";
        // }
        // out << "b_" << i << " =\n" << b.segment<state_dims>(i * state_dims).transpose().format(fmt) << "\n";
        // out << "lower_" << i << " =\n" << lower.segment<control_dims>(i * control_dims).transpose().format(fmt) << "\n";
        // out << "upper_" << i << " =\n" << upper.segment<control_dims>(i * control_dims).transpose().format(fmt) << "\n";
        out << "\n";
    }
}
/**
 * circle_offboard - fly circles with PX4 offboard control over ROS 2 (uXRCE-DDS).
 *
 * Arms, climbs, flies `laps` circles of `radius` metres around the take-off
 * point, returns to the centre and lands. Like ap_circle.py for ArduPilot, each
 * setpoint carries position plus velocity and acceleration feed-forward, and the
 * node prints the radius error at the end.
 *
 *   ros2 run drone_offboard circle_offboard
 *   ros2 run drone_offboard circle_offboard --ros-args -p radius:=5.0 -p altitude:=2.5 \
 *       -p speed:=0.8 -p yaw_mode:=outward -p laps:=1.0
 *
 * Parameters:
 *   radius, altitude [m], speed [m/s along the circle], laps
 *   yaw_mode     tangent (face the way you fly) | outward (face away from the centre) | fixed
 *   feedforward  false = position setpoints only, to compare tracking
 *   land         false = hover over the centre at the end instead of landing
 *
 * The straight legs (centre -> circle start, and back) are flown at `speed` and turn at most
 * YAW_RATE, so a camera on board can track them (visual odometry loses track on a sudden
 * 90 deg turn at 150 deg/s or a dash at 4 m/s).
 *
 * PX4 uses local NED: x north, y east, z down, so z = -5 is 5 m up.
 * If you switch modes in QGC during the flight, the node stops commanding and exits.
 */
#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>

#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <rclcpp/rclcpp.hpp>

using namespace std::chrono_literals;
using px4_msgs::msg::OffboardControlMode;
using px4_msgs::msg::TrajectorySetpoint;
using px4_msgs::msg::VehicleCommand;
using px4_msgs::msg::VehicleLocalPosition;
using px4_msgs::msg::VehicleStatus;

static constexpr float NaN = NAN;
static constexpr double RAMP_S = 3.0;     // seconds to build up from hover to circle speed
static constexpr double REACHED = 0.3;    // metres
static constexpr double SETTLED = 0.15;   // m/s horizontal: slow enough to land straight down
static constexpr double LAND_TOL = 0.1;   // metres from the centre before landing
static constexpr double SETTLE_TIMEOUT = 10.0;   // s after the return leg: land anyway if not settled
static constexpr double YAW_RATE = 15.0 * M_PI / 180.0;   // rad/s: max turn rate on the straight legs

class CircleOffboard : public rclcpp::Node
{
public:
	CircleOffboard() : Node("circle_offboard")
	{
		radius_ = declare_parameter("radius", 5.0);
		altitude_ = declare_parameter("altitude", 5.0);
		speed_ = declare_parameter("speed", 2.0);
		laps_ = declare_parameter("laps", 2.0);
		yaw_mode_ = declare_parameter("yaw_mode", std::string("tangent"));
		feedforward_ = declare_parameter("feedforward", true);
		land_ = declare_parameter("land", true);
		// PX4 adds _vN to topics whose message has MESSAGE_VERSION > 0. After a PX4
		// update, check `ros2 topic list | grep fmu/out` and override these if needed.
		const auto status_topic = declare_parameter("status_topic", std::string("/fmu/out/vehicle_status_v4"));
		const auto position_topic = declare_parameter("position_topic",
					    std::string("/fmu/out/vehicle_local_position_v1"));

		mode_pub_ = create_publisher<OffboardControlMode>("/fmu/in/offboard_control_mode", 10);
		setpoint_pub_ = create_publisher<TrajectorySetpoint>("/fmu/in/trajectory_setpoint", 10);
		command_pub_ = create_publisher<VehicleCommand>("/fmu/in/vehicle_command", 10);

		// PX4's /fmu/out topics are best-effort: a default (reliable) subscriber gets nothing.
		const auto qos = rclcpp::SensorDataQoS();
		status_sub_ = create_subscription<VehicleStatus>(status_topic, qos,
			      [this](const VehicleStatus::SharedPtr msg) { status_ = *msg; have_status_ = true; });
		position_sub_ = create_subscription<VehicleLocalPosition>(position_topic, qos,
				[this](const VehicleLocalPosition::SharedPtr msg) { pos_ = *msg; have_position_ = true; });

		timer_ = create_wall_timer(50ms, [this]() { tick(); });   // 20 Hz
		RCLCPP_INFO(get_logger(), "r=%.1f m, alt=%.1f m, v=%.1f m/s, %.1f laps, yaw=%s, feedforward=%s",
			    radius_, altitude_, speed_, laps_, yaw_mode_.c_str(), feedforward_ ? "on" : "off");
	}

private:
	enum class State { WaitForPx4, Prestream, Engage, Climb, ToStart, Circle, Return, Hover, Land, Done };

	void tick()
	{
		switch (state_) {
		case State::WaitForPx4:
			if (have_status_ && have_position_ && pos_.xy_valid && pos_.z_valid) {
				cn_ = pos_.x;
				ce_ = pos_.y;
				cruise_d_ = pos_.z - altitude_;
				fixed_yaw_ = pos_.heading;
				hold(cn_, ce_, cruise_d_, fixed_yaw_);
				enter(State::Prestream);

			} else if (elapsed() > 5.0) {
				RCLCPP_INFO(get_logger(), "waiting for PX4 status and a valid local position "
					    "(agent running? topic names right?)");
				state_t0_ = now().seconds();
			}
			break;

		case State::Prestream:
			// PX4 refuses OFFBOARD until it has been receiving setpoints for a while.
			if (elapsed() > 1.0) { enter(State::Engage); }
			break;

		case State::Engage:
			if (offboard() && armed()) {
				enter(State::Climb);

			} else if (now().seconds() - last_command_t_ > 1.0) {
				command(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.f, 6.f);   // custom mode 6 = OFFBOARD
				command(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.f);
				last_command_t_ = now().seconds();

				if (elapsed() > 10.0) {
					RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
							     "still not armed in OFFBOARD - check the QGC / pxh messages");
				}
			}
			break;

		case State::Climb:
			if (std::abs(pos_.z - cruise_d_) < REACHED) {
				start_leg(cn_ + radius_, ce_, yaw_at(0.0));   // start point: due north
				enter(State::ToStart);
			}
			break;

		case State::ToStart:
			if (fly_leg(elapsed()) && distance_to(cn_ + radius_, ce_) < REACHED) {
				enter(State::Circle);
			}
			break;

		case State::Circle:
			fly_circle(elapsed());
			break;

		case State::Return: {
			// Glide back to the centre, then wait until it has actually stopped there. LAND sent
			// while still moving makes PX4 brake and touch down about 1.5 m beyond the centre,
			// so every flight would start further from the yard's centre.
			const bool leg_done = fly_leg(elapsed());
			const bool settled = leg_done && distance_to(cn_, ce_) < LAND_TOL
					     && std::hypot(pos_.vx, pos_.vy) < SETTLED;
			const bool timed_out = elapsed() > leg_time() + SETTLE_TIMEOUT;

			if (!settled && timed_out) {
				RCLCPP_WARN(get_logger(), "not settled over the centre (%.2f m off) - landing here",
					    distance_to(cn_, ce_));
			}

			if (settled || timed_out) {
				if (land_) {
					command(VehicleCommand::VEHICLE_CMD_NAV_LAND);
					enter(State::Land);

				} else {
					enter(State::Hover);
				}
			}
			break;
		}

		case State::Hover:
			break;

		case State::Land:
			if (!armed()) {
				RCLCPP_INFO(get_logger(), "landed and disarmed - done");
				enter(State::Done);
				rclcpp::shutdown();
			}
			break;

		case State::Done:
			break;
		}

		// From climb onwards we own the vehicle only while it stays in OFFBOARD.
		const bool flying = state_ == State::Climb || state_ == State::ToStart || state_ == State::Circle
				    || state_ == State::Return || state_ == State::Hover;

		if (flying && !offboard()) {
			RCLCPP_WARN(get_logger(), "vehicle left OFFBOARD (mode changed in QGC or a failsafe) - "
				    "stopping, PX4 is in charge now");
			enter(State::Done);
			rclcpp::shutdown();
			return;
		}

		// PX4 needs the offboard "heartbeat" and a setpoint at > 2 Hz the whole time.
		if (flying || state_ == State::Prestream || state_ == State::Engage) {
			OffboardControlMode mode{};
			mode.position = true;   // velocity/acceleration in the setpoint act as feed-forward
			mode.timestamp = stamp();
			mode_pub_->publish(mode);
			setpoint_.timestamp = stamp();
			setpoint_pub_->publish(setpoint_);
		}
	}

	void fly_circle(double t)
	{
		// Angular speed ramps up over RAMP_S seconds, then stays constant.
		const double w_max = speed_ / radius_;
		double w, theta, w_dot;

		if (t < RAMP_S) {
			w = w_max * t / RAMP_S;
			theta = w_max * t * t / (2.0 * RAMP_S);
			w_dot = w_max / RAMP_S;

		} else {
			w = w_max;
			theta = w_max * (t - RAMP_S / 2.0);
			w_dot = 0.0;
		}

		if (theta >= 2.0 * M_PI * laps_) {
			report_errors();
			start_leg(cn_, ce_, setpoint_.yaw);   // back to the centre, keep the heading
			enter(State::Return);
			return;
		}

		const double c = std::cos(theta), s = std::sin(theta);
		setpoint_.position = {float(cn_ + radius_ * c), float(ce_ + radius_ * s), float(cruise_d_)};

		if (feedforward_) {
			setpoint_.velocity = {float(-radius_ * w * s), float(radius_ * w * c), 0.f};
			// centripetal (towards the centre) + tangential (only while ramping up)
			setpoint_.acceleration = {float(-radius_ * w * w * c - radius_ * w_dot * s),
						  float(-radius_ * w * w * s + radius_ * w_dot * c), 0.f};

		} else {
			setpoint_.velocity = {NaN, NaN, NaN};
			setpoint_.acceleration = {NaN, NaN, NaN};
		}

		setpoint_.yaw = float(yaw_at(theta));

		// Radius error, skipping the first quarter lap while the speed builds up.
		if (theta > M_PI / 2.0 && pos_.timestamp != last_error_stamp_) {
			last_error_stamp_ = pos_.timestamp;
			const double e = std::hypot(pos_.x - cn_, pos_.y - ce_) - radius_;
			err_sum_ += e;
			err_sq_sum_ += e * e;
			err_worst_ = std::abs(e) > std::abs(err_worst_) ? e : err_worst_;
			err_n_++;
		}
	}

	double yaw_at(double theta) const
	{
		double yaw = fixed_yaw_;

		if (yaw_mode_ == "tangent") {
			yaw = theta + M_PI / 2.0;   // angle grows towards east, so travel is 90 deg ahead

		} else if (yaw_mode_ == "outward") {
			yaw = theta;
		}

		return wrap_pi(yaw);
	}

	static double wrap_pi(double a) { return std::atan2(std::sin(a), std::cos(a)); }   // to [-pi, pi]

	// A straight leg from the current setpoint to (n, e) at cruise height, turning to `yaw`.
	void start_leg(double n, double e, double yaw)
	{
		leg_n0_ = setpoint_.position[0];
		leg_e0_ = setpoint_.position[1];
		leg_n1_ = n;
		leg_e1_ = e;
		leg_yaw0_ = setpoint_.yaw;
		leg_dyaw_ = wrap_pi(yaw - leg_yaw0_);
	}

	// Seconds the leg takes: moving at speed_ and turning at YAW_RATE, whichever is slower.
	double leg_time() const
	{
		return std::max(std::hypot(leg_n1_ - leg_n0_, leg_e1_ - leg_e0_) / speed_, std::abs(leg_dyaw_) / YAW_RATE);
	}

	// Slides the setpoint along the leg (with velocity feed-forward) and turns at most YAW_RATE.
	// Returns true once the setpoint is at the end, position and heading.
	bool fly_leg(double t)
	{
		const double dn = leg_n1_ - leg_n0_, de = leg_e1_ - leg_e0_;
		const double len = std::hypot(dn, de);
		const double s = std::min(speed_ * t, len);
		const double un = len > 1e-6 ? dn / len : 0.0, ue = len > 1e-6 ? de / len : 0.0;
		const double v = s < len ? speed_ : 0.0;
		const double turned = std::min(YAW_RATE * t, std::abs(leg_dyaw_));

		setpoint_.position = {float(leg_n0_ + un * s), float(leg_e0_ + ue * s), float(cruise_d_)};
		setpoint_.velocity = {float(un * v), float(ue * v), 0.f};
		setpoint_.acceleration = {NaN, NaN, NaN};
		setpoint_.jerk = {NaN, NaN, NaN};
		setpoint_.yaw = float(wrap_pi(leg_yaw0_ + std::copysign(turned, leg_dyaw_)));
		setpoint_.yawspeed = NaN;
		return s >= len && turned >= std::abs(leg_dyaw_);
	}

	void report_errors() const
	{
		if (err_n_ == 0) { return; }

		RCLCPP_INFO(get_logger(), "radius error over %d samples: mean %+.2f m (negative = inside), "
			    "RMS %.2f m, worst %+.2f m", err_n_, err_sum_ / err_n_, std::sqrt(err_sq_sum_ / err_n_),
			    err_worst_);
	}

	void hold(double n, double e, double d, double yaw)
	{
		setpoint_.position = {float(n), float(e), float(d)};
		setpoint_.velocity = {NaN, NaN, NaN};
		setpoint_.acceleration = {NaN, NaN, NaN};
		setpoint_.jerk = {NaN, NaN, NaN};
		setpoint_.yaw = float(yaw);
		setpoint_.yawspeed = NaN;
	}

	void command(uint32_t cmd, float param1 = 0.f, float param2 = 0.f)
	{
		VehicleCommand msg{};
		msg.command = cmd;
		msg.param1 = param1;
		msg.param2 = param2;
		msg.target_system = status_.system_id ? status_.system_id : 1;   // MAV_SYS_ID of this PX4
		msg.target_component = 1;
		msg.source_system = 1;
		msg.source_component = 1;
		msg.from_external = true;
		msg.timestamp = stamp();
		command_pub_->publish(msg);
	}

	void enter(State s)
	{
		static const char *names[] = {"WaitForPx4", "Prestream", "Engage", "Climb", "ToStart",
					      "Circle", "Return", "Hover", "Land", "Done"
					     };
		RCLCPP_INFO(get_logger(), "-> %s", names[static_cast<int>(s)]);
		state_ = s;
		state_t0_ = now().seconds();
	}

	double elapsed() { return now().seconds() - state_t0_; }
	double distance_to(double n, double e) const { return std::hypot(pos_.x - n, pos_.y - e); }
	bool offboard() const { return status_.nav_state == VehicleStatus::NAVIGATION_STATE_OFFBOARD; }
	bool armed() const { return status_.arming_state == VehicleStatus::ARMING_STATE_ARMED; }
	uint64_t stamp() { return get_clock()->now().nanoseconds() / 1000; }   // PX4 converts via timesync

	double radius_, altitude_, speed_, laps_;
	std::string yaw_mode_;
	bool feedforward_, land_;

	rclcpp::Publisher<OffboardControlMode>::SharedPtr mode_pub_;
	rclcpp::Publisher<TrajectorySetpoint>::SharedPtr setpoint_pub_;
	rclcpp::Publisher<VehicleCommand>::SharedPtr command_pub_;
	rclcpp::Subscription<VehicleStatus>::SharedPtr status_sub_;
	rclcpp::Subscription<VehicleLocalPosition>::SharedPtr position_sub_;
	rclcpp::TimerBase::SharedPtr timer_;

	VehicleStatus status_{};
	VehicleLocalPosition pos_{};
	bool have_status_{false}, have_position_{false};
	TrajectorySetpoint setpoint_{};

	State state_{State::WaitForPx4};
	double state_t0_{now().seconds()};
	double last_command_t_{0.0};
	double cn_{0.0}, ce_{0.0}, cruise_d_{0.0}, fixed_yaw_{0.0};   // circle centre (NED) and cruise z
	double leg_n0_{0.0}, leg_e0_{0.0}, leg_n1_{0.0}, leg_e1_{0.0}, leg_yaw0_{0.0}, leg_dyaw_{0.0};

	uint64_t last_error_stamp_{0};
	double err_sum_{0.0}, err_sq_sum_{0.0}, err_worst_{0.0};
	int err_n_{0};
};

int main(int argc, char *argv[])
{
	rclcpp::init(argc, argv);
	rclcpp::spin(std::make_shared<CircleOffboard>());
	rclcpp::shutdown();
	return 0;
}

function motm_ros_smoke_test()
%MOTM_ROS_SMOKE_TEST  Check that MATLAB talks to the running Gazebo sim over ROS 2.
%   Start the sim first (see README "MATLAB connection"), then:  ./start_matlab.sh -batch "motm_ros_smoke_test"
%   1. receives one /joint_states and one /odom message and prints them
%   2. publishes geometry_msgs/TwistStamped on /cmd_vel at 0.1 m/s for 1 s of SIM time (stamps from /clock)
%   3. verifies /odom x increased, then sends zero and verifies the base stopped.
    fprintf('RMW=%s  ROS_DOMAIN_ID=%s  DISCOVERY=%s\n', getenv('RMW_IMPLEMENTATION'), ...
        getenv('ROS_DOMAIN_ID'), getenv('ROS_AUTOMATIC_DISCOVERY_RANGE'));
    node = ros2node("/motm_matlab_smoke");
    be = {"Reliability","besteffort","Durability","volatile","Depth",10};   % matches any publisher QoS

    st = containers.Map();                                      % latest messages, filled by callbacks
    subJs  = ros2subscriber(node, "/joint_states", "sensor_msgs/JointState", @(m) store(st,'js',m), be{:});
    subOd  = ros2subscriber(node, "/odom", "nav_msgs/Odometry", @(m) store(st,'odom',m), be{:});
    subClk = ros2subscriber(node, "/clock", "rosgraph_msgs/Clock", @(m) store(st,'clock',m), be{:}); %#ok<NASGU>
    pubCmd = ros2publisher(node, "/cmd_vel", "geometry_msgs/TwistStamped");

    % --- 1. one message of each (discovery in a fresh process takes a few seconds) -------------------------
    js = receive(subJs, 30);
    od = receive(subOd, 30);
    fprintf('\n/joint_states (%d joints):\n', numel(js.name));
    for k = 1:numel(js.name)
        fprintf('   %-28s pos=% .4f\n', char(js.name{k}), js.position(k));
    end
    p = od.pose.pose.position; v = od.twist.twist;
    fprintf('\n/odom frame=%s child=%s  x=%.4f y=%.4f  vx=%.4f wz=%.4f\n', char(od.header.frame_id), ...
        char(od.child_frame_id), p.x, p.y, v.linear.x, v.angular.z);

    waitFor(@() isKey(st,'clock'), 20, 'no /clock (sim running? use_sim_time bridge?)');
    pause(2);                                                   % let the /cmd_vel publisher/subscriber match

    % --- 2. drive 0.1 m/s for 1 s of sim time ---------------------------------------------------------------
    x0 = st('odom').pose.pose.position.x;
    msg = ros2message(pubCmd);
    msg.header.frame_id = 'base_footprint';
    msg.twist.linear.x = 0.1;
    drive(msg, pubCmd, st, 1.0);

    % --- 3. verify, then stop ---------------------------------------------------------------------------------
    x1 = st('odom').pose.pose.position.x;
    msg.twist.linear.x = 0;
    drive(msg, pubCmd, st, 1.5);                                % > cmd_vel_timeout (0.5 s): wheels brake
    x2 = st('odom').pose.pose.position.x;
    vend = st('odom').twist.twist.linear.x;
    fprintf('\nodom x: start %.4f  after 1 s @0.1 m/s: %.4f (dx=%.4f)  after stop: %.4f  final vx=%.5f\n', x0, x1, x1-x0, x2, vend);
    assert(x1 - x0 > 0.05, 'FAIL: /odom x did not increase enough (dx=%.4f)', x1 - x0);
    assert(abs(vend) < 0.01, 'FAIL: base did not stop (vx=%.4f)', vend);
    fprintf('SMOKE TEST PASSED\n');
end

function store(st, key, m)
    st(key) = m; %#ok<NASGU>
end

function t = simTime(st)
    c = st('clock').clock; t = double(c.sec) + 1e-9*double(c.nanosec);
end

function drive(msg, pub, st, dur)
    % publish at 50 Hz (wall pacing) for `dur` seconds of SIM time, header stamped with sim time
    t0 = simTime(st); 
    while simTime(st) - t0 < dur
        c = st('clock').clock;
        msg.header.stamp.sec = int32(c.sec); msg.header.stamp.nanosec = uint32(c.nanosec);
        send(pub, msg);
        pause(0.02);
    end
end

function waitFor(cond, timeout, errmsg)
    t = tic;
    while ~cond()
        if toc(t) > timeout, error(errmsg); end
        pause(0.1);
    end
end

function tests = test_capture_ros2_dds
tests = functiontests(localfunctions);
end

function testInvalidDomain(testCase)
verifyError(testCase,@()capture_ros2_dds(233,1),'dds:Domain')
end

function testHistoryMode(testCase)
verifyError(testCase,@()capture_ros2_dds(88,1,[],"","invalid"),'dds:Mode')
verifyError(testCase,@()capture_ros2_dds(88,1,[],"","off","missing.mat"),'dds:Resume')
verifyError(testCase,@()capture_ros2_dds(88,.4,[],"","required"),'dds:HistoryMissing')
end

function testInvalidTime(testCase)
verifyError(testCase,@()capture_ros2_dds(88,-1),'dds:Duration')
end

function testInvalidPeer(testCase)
verifyError(testCase,@()capture_ros2_dds(88,1,[], "8.8.8.8"),'dds:Peer')
verifyError(testCase,@()capture_ros2_dds(88,1,[], "100.110.123.333"),'dds:Peer')
end

function testInvalidTopics(testCase)
verifyError(testCase,@()capture_ros2_dds(88,1,["oops","std_msgs/String"]),'dds:Topics')
verifyError(testCase,@()capture_ros2_dds(88,1,["/a","std_msgs/String";"/a","std_msgs/String"]),'dds:Topics')
verifyError(testCase,@()capture_ros2_dds(88,1,["/a","not_a_type"]),'dds:Topics')
end

function testEmptyCaptureRestoresSettings(testCase)
keys={'RMW_IMPLEMENTATION','ROS_LOCALHOST_ONLY','CYCLONEDDS_URI','ROS_AUTOMATIC_DISCOVERY_RANGE','ROS_STATIC_PEERS'};
before=cellfun(@getenv,keys,'UniformOutput',false);
verifyError(testCase,@()capture_ros2_dds(88,0.5,["/dds_test_absent_135213","nav_msgs/Odometry"]),'dds:Missing')
verifyEqual(testCase,cellfun(@getenv,keys,'UniformOutput',false),before)
end

function testMissingStreamKeepsDiagnostics(testCase)
log = evalc("try,capture_ros2_dds(88,0.4,[""/dds_test_absent_135213"",""sensor_msgs/Imu""]);catch e, id=e.identifier;end");
verifyEqual(testCase,id,'dds:Missing')
folder = regexp(log,'(?m)^.+/runs/matlab_dds/\d{8}_\d{6}$','match','once');
verifyNotEmpty(testCase,folder)
stats = readtable(fullfile(folder,'counts.csv'));
verifyEqual(testCase,stats.samples,0)
verifyTrue(testCase,isnan(stats.maxGapMs))
data = load(fullfile(folder,'capture.mat'));
verifyTrue(testCase,isfield(data.meta,'observeStart'))
verifyTrue(testCase,isfield(data.meta,'observeEnd'))
end

function testTimingWindowExcludesTeardown(testCase)
log = evalc("try,capture_ros2_dds(88,0.35,[""/dds_test_absent_135213"",""sensor_msgs/Imu""]);catch e, id=e.identifier;end");
verifyEqual(testCase,id,'dds:Missing')
folder = regexp(log,'(?m)^.+/runs/matlab_dds/\d{8}_\d{6}$','match','once');
saved = load(fullfile(folder,'capture.mat'));
verifyGreaterThanOrEqual(testCase,saved.meta.observeEnd-saved.meta.observeStart,0.35)
verifyGreaterThanOrEqual(testCase,saved.meta.closedAt,saved.meta.observeEnd)
end

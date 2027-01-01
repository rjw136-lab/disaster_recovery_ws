function [messages,seq] = read_dds_history(source,topic)
%READ_DDS_HISTORY Decode recorded ROS 2 Humble CDR1 data without a publisher.
%   [scans,seq] = read_dds_history("history.mat","/scan")
%   The caller can also supply the history struct returned by merge_dds_history.
%   Check history.complete and history.missing before treating a run as complete.
if ~isstruct(source)
    saved = load(source,"history");
    source = saved.history;
end
if nargin<2
    take = true(size(source.seq));
else
    topic = string(topic);
    assert(isscalar(topic) && ismember(topic,["/odom","/imu","/scan"]), ...
        'dds:Topics','Expected /odom, /imu, or /scan.')
    take = source.topic==topic;
end
seq = source.seq(take);
messages = cell(numel(seq),1);
k = 0;
[~,~,order] = computer;
templates = struct();
for i=find(take(:))'
    name = char(extractAfter(source.topic(i),"/"));
    if ~isfield(templates,name)
        switch name
            case 'odom', kind = "nav_msgs/Odometry";
            case 'imu', kind = "sensor_msgs/Imu";
            case 'scan', kind = "sensor_msgs/LaserScan";
            otherwise, error('dds:Topics','Unexpected sensor type.')
        end
        templates.(name) = ros2message(kind);
    end
    k = k+1;
    messages{k} = decode(templates.(name),matlab.net.base64decode(source.cdr(i)),order);
end
end

function m = decode(m,bytes,order)
% CDR alignment is relative to the end of the four-byte encapsulation.
check(numel(bytes)>=4 && bytes(1)==0 && bytes(2)<=1)
swap = (bytes(2)==1) ~= (order=='L');
data = bytes(5:end);
pos = 0;
m.header.stamp.sec = number('int32',1,4);
m.header.stamp.nanosec = number('uint32',1,4);
check(m.header.stamp.nanosec<1e9)
m.header.frame_id = textField();
switch m.MessageType
    case 'sensor_msgs/LaserScan'
        fields = {'angle_min','angle_max','angle_increment','time_increment','scan_time','range_min','range_max'};
        v = number('single',7,4);
        for j=1:7, m.(fields{j})=v(j); end
        m.ranges = vector();
        m.intensities = vector();
    case 'sensor_msgs/Imu'
        m.orientation = xyz(m.orientation,4);
        m.orientation_covariance = number('double',9,8);
        m.angular_velocity = xyz(m.angular_velocity,3);
        m.angular_velocity_covariance = number('double',9,8);
        m.linear_acceleration = xyz(m.linear_acceleration,3);
        m.linear_acceleration_covariance = number('double',9,8);
    case 'nav_msgs/Odometry'
        m.child_frame_id = textField();
        m.pose.pose.position = xyz(m.pose.pose.position,3);
        m.pose.pose.orientation = xyz(m.pose.pose.orientation,4);
        m.pose.covariance = number('double',36,8);
        m.twist.twist.linear = xyz(m.twist.twist.linear,3);
        m.twist.twist.angular = xyz(m.twist.twist.angular,3);
        m.twist.covariance = number('double',36,8);
end
check(pos==numel(data))

    function v = number(type,n,width)
        pos = pos+mod(-pos,width);
        last = pos+n*width;
        check(last<=numel(data))
        v = typecast(data(pos+1:last),type);
        if swap, v = swapbytes(v); end
        v = v(:);
        pos = last;
    end

    function out = textField()
        n = double(number('uint32',1,4));
        check(n>=1 && pos+n<=numel(data) && data(pos+n)==0)
        out = native2unicode(data(pos+1:pos+n-1),'UTF-8');
        pos = pos+n;
    end

    function a = vector()
        n = double(number('uint32',1,4));
        if n>0, a = number('single',n,4); else, a = single([]); end
    end

    function obj = xyz(obj,n)
        a = number('double',n,8);
        obj.x = a(1);
        obj.y = a(2);
        obj.z = a(3);
        if n==4, obj.w = a(4); end
    end
end

function check(ok)
assert(ok,'dds:CDR','Invalid or unsupported ROS 2 sensor CDR.')
end

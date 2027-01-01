function folder = capture_ros2_dds(domain,duration,topics,peer,mode,resume)
%CAPTURE_ROS2_DDS Receive bounded, read-only MATLAB snapshots of ROS 2 streams.
%   folder = capture_ros2_dds(88,15)
%   folder = capture_ros2_dds(88,15,["/imu","sensor_msgs/Imu"])
%   Use an explicit Tailscale IPv4 peer as argument four for remote capture.
%   Use "required" to check the full sensor history, "off" to skip it.
%   An optional sixth argument names a prior history.mat from this session.
%   Start the publisher separately. No command or controller is started here.
if nargin < 3 || isempty(topics)
    topics = ["/odom","nav_msgs/Odometry";"/scan","sensor_msgs/LaserScan"];
end
if nargin < 4, peer = ""; end
if nargin < 5, mode = ""; end
if nargin < 6, resume = ""; end
mode = string(mode);
resume = string(resume);
topics = string(topics);
peer = string(peer);
assert(isnumeric(domain) && isreal(domain) && isscalar(domain) && ...
    ismember(domain,0:232),'dds:Domain','Specify an integer ROS domain (0-232).')
assert(isnumeric(duration) && isreal(duration) && isscalar(duration) && ...
    isfinite(duration) && duration>0,'dds:Duration','Specify positive seconds.')
assert(ismatrix(topics) && size(topics,2)==2 && ~any(ismissing(topics),'all') && ...
    numel(unique(topics(:,1)))==size(topics,1) && ...
    all(matches(topics(:,1),regexpPattern("(/[A-Za-z_]\w*)+"))) && ...
    all(matches(topics(:,2),regexpPattern("[a-z][a-z0-9_]*/[A-Z][A-Za-z0-9]*"))), ...
    'dds:Topics','Use unique absolute topics and package/Message pairs.')
assert(isscalar(peer) && ~ismissing(peer),'dds:Peer','Expected one peer.')
assert(isscalar(mode) && ismember(mode,["","auto","off","required"]),'dds:Mode','Unknown journal mode.')
assert(isscalar(resume) && ~ismissing(resume) && (resume=="" || ...
    (mode=="required" && isfile(resume))),'dds:Resume','Use required mode and an existing history.mat.')
if mode==""
    mode = "auto";
    if peer=="", mode = "off"; end
end
previous = [];
if resume~=""
    saved = load(resume,"history");
    previous = saved.history;
end
if peer==""
    interface = "lo";
    address = "127.0.0.1";
else
    bytes = str2double(split(peer,"."));
    assert(matches(peer,regexpPattern("[0-9]{1,3}(\.[0-9]{1,3}){3}")) && ...
        bytes(1)==100 && bytes(2)>=64 && bytes(2)<=127 && all(bytes<=255), ...
        'dds:Peer','Use a Tailscale IPv4 peer or omit it for loopback.')
    interface = "tailscale0";
    address = peer;
end

% Keep each observer profile local to this invocation. Humble and the R2025b
% ROS stack use incompatible rmw_dds_common/Gid lengths for graph metadata.
profile = "<CycloneDDS><Domain Id=""any"">" + ...
    "<General><Interfaces><NetworkInterface name="""+interface+"""/></Interfaces>" + ...
    "<AllowMulticast>false</AllowMulticast></General>" + ...
    "<Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>32</MaxAutoParticipantIndex>" + ...
    "<Peers><Peer address="""+address+"""/></Peers></Discovery>" + ...
    "<Partitioning><IgnoredPartitions><IgnoredPartition DCPSPartitionTopic=""*.ros_discovery_info""/>" + ...
    "</IgnoredPartitions></Partitioning></Domain></CycloneDDS>";
% A second observer can be starting on another domain in the same second.
% Reserve a new folder before creating either node or starting its clock.
for attempt = 1:10
    nowKST = datetime('now','TimeZone','Asia/Seoul','Format','yyyyMMdd_HHmmss');
    folder = fullfile(string(getenv("HOME")),"ws","runs","matlab_dds",string(nowKST));
    [ok,msg] = mkdir(folder);
    if ~ok || isempty(msg) || ~isfolder(folder), break, end
    pause(1)
end
assert(ok && isempty(msg),'dds:Output','Output directory not unique or unavailable: %s',folder)
writelines("MATLAB ROS 2 DDS 수신 기록. 도메인 "+domain+" "+join(topics(:,1),", "),fullfile(folder,"PURPOSE.md"))
disp(folder)
uri = fullfile(folder,"observer.xml");
writelines(profile,uri)
keys = {'ROS_LOCALHOST_ONLY','ROS_AUTOMATIC_DISCOVERY_RANGE','ROS_STATIC_PEERS','RMW_IMPLEMENTATION','CYCLONEDDS_URI'};
old = cellfun(@getenv,keys,'UniformOutput',false);
cleanup = onCleanup(@()restore_env(keys,old));
setenv('ROS_LOCALHOST_ONLY','')
setenv('ROS_AUTOMATIC_DISCOVERY_RANGE','SYSTEM_DEFAULT')
setenv('ROS_STATIC_PEERS','')
setenv('RMW_IMPLEMENTATION','rmw_cyclonedds_cpp')
setenv('CYCLONEDDS_URI',"file://"+uri)
meta = struct('version',version,'platform',computer,'toolbox',ver('ros'), ...
    'licensed',license('test','ROS_Toolbox'),'subscriber',which('ros2subscriber'), ...
    'node',which('ros2node'),'profile',profile,'domain',domain,'duration',duration, ...
    'topics',topics,'qos',"best effort, volatile, depth 100",'created',string(nowKST));
meta.historyMode = mode;
meta.resume = resume;
assert(meta.licensed,'dds:License','ROS Toolbox license unavailable.')
node = ros2node("/matlab_observer_"+string(nowKST),domain);
n = size(topics,1);
messages = repmat({{}},n,1);
arrival = repmat({[]},n,1);
subs = cell(n,1);
archive = {};
pages = strings(0,1);
states = strings(0,1);
pageTimes = zeros(0,1);
stateTimes = zeros(0,1);
accepting = false;
timer = tic;
collect = mode~="off";
if collect
    meta.historyQoS = "reliable, transient local, depth 256 pages / 1 status";
    archive{1} = ros2subscriber(node,"/_matlab_dds/v1/pages","std_msgs/String", ...
        @receive_page,Reliability="reliable",Durability="transientlocal",Depth=256);
    archive{2} = ros2subscriber(node,"/_matlab_dds/v1/status","std_msgs/String", ...
        @receive_state,Reliability="reliable",Durability="transientlocal",Depth=1);
end
for i=1:n
    subs{i} = ros2subscriber(node,topics(i,1),topics(i,2), ...
        @(msg)receive_sample(i,msg),Reliability="besteffort",Depth=100);
end
meta.observeStart = toc(timer);
accepting = true;
nextReport = meta.observeStart+1;
while toc(timer)-meta.observeStart < duration
    pause(0.002)
    elapsed = toc(timer);
    if elapsed >= nextReport
        fprintf('%.1f s',elapsed-meta.observeStart)
        for j=1:n
            if isempty(arrival{j})
                fprintf('  %s waiting',topics(j,1))
            else
                fprintf('  %s %d (last %.0f ms ago)',topics(j,1), ...
                    numel(arrival{j}),1000*(elapsed-arrival{j}(end)))
            end
        end
        fprintf('\n')
        nextReport = elapsed+1;
    end
end
accepting = false;
meta.observeEnd = toc(timer);
collect = false;
clear subs archive node
meta.closedAt = toc(timer);
count = cellfun(@numel,messages);
matFormat = "-v7";
info = whos("messages");
if info.bytes >= 2^30, matFormat = "-v7.3"; end
save(fullfile(folder,"capture.mat"),"messages","arrival","meta","count",matFormat)
summary = table(topics(:,1),topics(:,2),count,'VariableNames',{'topic','type','samples'});
summary.maxGapMs = nan(n,1);
summary.lastAgeMs = nan(n,1);
for j=1:n
    if count(j) >= 2
        summary.maxGapMs(j) = 1000*max(diff(arrival{j}));
    end
    if count(j) > 0
        summary.lastAgeMs(j) = 1000*(meta.observeEnd-arrival{j}(end));
    end
end
writetable(summary,fullfile(folder,"counts.csv"))
disp(summary)
if mode~="off"
    save(fullfile(folder,"history_packets.mat"),"pages","states","pageTimes","stateTimes","meta","-v7.3")
    if isempty(pages) && isempty(states) && mode=="auto"
        disp("No journal found. Only live records are available.")
    else
        history = merge_dds_history(pages,states,previous);
        save(fullfile(folder,"history.mat"),"history","meta","-v7.3")
        fprintf('DDS history %s  %d/%d records  %d duplicates  %d missing ranges  %d errors\n', ...
            history.session,numel(history.seq),history.through,history.duplicates, ...
            size(history.missing,1),history.errors)
        if ~history.complete
            if mode=="required"
                error('dds:HistoryIncomplete','Incomplete journal. See history.mat and history_packets.mat.')
            end
            warning('dds:HistoryIncomplete','Incomplete journal. See history.mat and history_packets.mat.')
        end
    end
end
assert(all(count>0),'dds:Missing','No data for %s. Check domain, peers, publisher and QoS.', ...
    strjoin(topics(count==0,1),', '))

    function receive_sample(k,m)
        if ~accepting, return, end
        arrival{k}(end+1) = toc(timer);
        messages{k}{end+1} = m;
    end

    function receive_page(m)
        if ~collect, return, end
        pageTimes(end+1,1) = toc(timer);
        pages(end+1,1) = string(m.data);
    end

    function receive_state(m)
        if ~collect, return, end
        stateTimes(end+1,1) = toc(timer);
        states(end+1,1) = string(m.data);
    end
end

function restore_env(keys,old)
for i=1:numel(keys)
    setenv(keys{i},old{i});
end
end

function tests = test_dds_history
tests = functiontests(localfunctions);
end

function testOrderDuplicateAndResume(t)
h1 = merge_dds_history(page(1,2),mark(2));
h = merge_dds_history([page(4,2);page(2,2);page(4,2)],mark(5),h1);
verifyEqual(t,h.seq,(1:5)')
verifyEqual(t,h.topic,repmat("/scan",5,1))
verifyTrue(t,h.complete)
verifyEqual(t,h.duplicates,3)
verifyEmpty(t,h.missing)
end

function testMissingPrefixMiddleAndTail(t)
h = merge_dds_history([page(2,2);page(5,1)],mark(8));
verifyFalse(t,h.complete)
verifyEqual(t,h.missing,[1 1;4 4;6 8])
h = merge_dds_history(strings(0,1),mark(0));
verifyFalse(t,h.complete)
h = merge_dds_history(page(1,2),strings(0,1));
verifyFalse(t,h.complete)
end

function testCollisionAndRestart(t)
other = replace(page(2,1),"AQIDBA==","AwMDAw==");
verifyError(t,@()merge_dds_history([page(1,2);other],mark(2)),'dds:Conflict')
h = merge_dds_history(page(1,2),mark(2));
verifyError(t,@()merge_dds_history(page(1,2),replace(mark(2),session(),"b"+extractAfter(session(),1))), ...
    'dds:Session')
verifyError(t,@()merge_dds_history(replace(page(1,2),session(),"b"+extractAfter(session(),1)), ...
    replace(mark(2),session(),"b"+extractAfter(session(),1)),h),'dds:Session')
end

function testInvalidAndErrorCount(t)
verifyError(t,@()merge_dds_history(replace(page(1,1),"/scan","/cmd_vel"),mark(1)),'dds:Packet')
verifyError(t,@()merge_dds_history(page(0,1),mark(1)),'dds:Packet')
verifyError(t,@()merge_dds_history(replace(page(1,1),"AQIDBA==","@"),mark(1)),'dds:Packet')
h = merge_dds_history(page(1,1),replace(mark(1),'"errors":0','"errors":1'));
verifyFalse(t,h.complete)
end

function testHumbleCDR(t)
% rclpy.serialization.serialize_message, ROS 2 Humble, including NaN and an empty array.
q = struct('topic',"/scan",'seq',4, ...
    'cdr',"AAEAAPv///8VAAAABAAAAHh5egAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAwAAAAAAgD8AAIB/AADAfwAAAAA=");
[decoded,seq] = read_dds_history(q,"/scan");
verifyEqual(t,seq,4)
m = decoded{1};
verifyEqual(t,m.header.frame_id,'xyz')
verifyEqual(t,m.header.stamp.sec,int32(-5))
verifyEqual(t,m.header.stamp.nanosec,uint32(21))
verifyEqual(t,m.ranges,single([1;Inf;NaN]))
verifyEqual(t,m.intensities,single([]))
verifyEmpty(t,read_dds_history(q,"/odom"))
q.cdr = extractBefore(q.cdr,25);
verifyError(t,@()read_dds_history(q),'dds:CDR')
end

function text = page(first,n)
q = struct('session',session(),'first',first,'v',1);
q.rows = repmat({'/scan:AQIDBA=='},n,1);
text = string(jsonencode(q));
end

function text = mark(n)
text = string(jsonencode(struct('session',session(),'v',1,'errors',0,'through',n)));
end

function value = session()
value = "abcdef0123456789abcdef0123456789";
end

function history = merge_dds_history(pages,states,previous)
%MERGE_DDS_HISTORY Reassemble a single journal. Never insert old data into live callbacks.
%   missing contains inclusive sequence ranges. through is the last known
%   sealed record, not a count of samples produced by a physical sensor.
if nargin < 3, previous = []; end
pages = string(pages(:));
states = string(states(:));
session = "";
through = 0;
errors = 0;
n = numel(pages);
ids = cell(n+1,1);
rows = cell(n+1,1);
ids{1} = zeros(0,1);
rows{1} = strings(0,1);
if ~isempty(previous)
    checkSession(previous.session)
    ids{1} = previous.seq(:);
    rows{1} = previous.topic(:)+":"+previous.cdr(:);
    through = previous.through;
    errors = previous.errors;
    valid(isCount(through) && isCount(errors) && numel(ids{1})==numel(rows{1}) && ...
        all(ids{1}>=1 & ids{1}<=through & ids{1}==fix(ids{1})))
end
for i=1:numel(states)
    q = packet(states(i));
    valid(isfield(q,'errors') && isfield(q,'through') && isCount(q.errors) && isCount(q.through))
    errors = max(errors,q.errors);
    through = max(through,q.through);
end
for i=1:n
    q = packet(pages(i));
    valid(isfield(q,'first') && isCount(q.first) && q.first>=1 && q.first<=flintmax-32 ...
        && isfield(q,'rows') && iscellstr(q.rows) && isvector(q.rows) && numel(q.rows)<=32)
    rows{i+1} = string(q.rows(:));
    ids{i+1} = q.first+(0:numel(q.rows)-1)';
end
assert(session~="",'dds:HistoryMissing','No journal session received.')
seq = vertcat(ids{:});
records = vertcat(rows{:});
topic = extractBefore(records,":");
cdr = extractAfter(records,":");
valid(all(ismember(topic,["/odom","/imu","/scan"])) && ~any(ismissing(cdr)) && ...
    all(strlength(cdr)<=54616 & mod(strlength(cdr),4)==0 & ...
    matches(cdr,regexpPattern("[A-Za-z0-9+/]+={0,2}"))))
[seq,order] = sort(seq);
topic = topic(order);
cdr = cdr(order);
dup = find(diff(seq)==0);
assert(all(topic(dup)==topic(dup+1) & cdr(dup)==cdr(dup+1)), ...
    'dds:Conflict','A session and sequence number contain conflicting data.')
seq(dup) = [];
topic(dup) = [];
cdr(dup) = [];
through = max([through;seq]);
edges = [0;seq;through+1];
gaps = find(diff(edges)>1);
missing = [edges(gaps)+1 edges(gaps+1)-1];
complete = ~isempty(states) && n>0 && ~isempty(seq) && isempty(gaps) && errors==0;
history = struct('session',session,'seq',seq,'topic',topic,'cdr',cdr,'through',through, ...
    'missing',missing,'duplicates',numel(dup),'errors',errors,'complete',complete);

    function q = packet(text)
        valid(~ismissing(text) && strlength(text)<60000)
        q = jsondecode(text);
        valid(isscalar(q) && isstruct(q) && isfield(q,'v') && isequal(q.v,1) && isfield(q,'session'))
        checkSession(q.session)
    end

    function checkSession(value)
        s = string(value);
        valid(isscalar(s) && ~ismissing(s) && matches(s,regexpPattern("[0-9a-f]{32}")))
        assert(session=="" || session==s,'dds:Session','Recorder changed. Keep separate sessions.')
        session = s;
    end
end

function valid(ok)
assert(ok,'dds:Packet','Invalid DDS history record.')
end

function ok = isCount(x)
ok = isnumeric(x) && isscalar(x) && isfinite(x) && x>=0 && x==fix(x) && x<flintmax;
end

"""Single-writer, content-bound campaign checkpoints."""

from __future__ import annotations

from hashlib import sha256
from math import isfinite
from pathlib import Path
import sqlite3
import zlib

from . import codec, holds, model as m
from .model import Checkpoint, CheckpointState, JobRecord, RunIdentity, SearchConfig, StartProvenance

_SCHEMA = (
    '''CREATE TABLE header (singleton INTEGER PRIMARY KEY CHECK(singleton = 1), identity BLOB NOT NULL,
         config BLOB NOT NULL, config_hash TEXT NOT NULL, snapshot BLOB, snapshot_hash TEXT)''',
    '''CREATE TABLE frontier (singleton INTEGER PRIMARY KEY CHECK(singleton = 1), next_index INTEGER NOT NULL,
         runtime_s REAL NOT NULL, stop TEXT NOT NULL)''',
    '''CREATE TABLE attempts (idx INTEGER PRIMARY KEY CHECK(idx >= 0), provenance BLOB, provenance_hash TEXT)''',
    '''CREATE TABLE jobs (id TEXT PRIMARY KEY, idx INTEGER NOT NULL REFERENCES attempts(idx), parent TEXT,
         stage TEXT NOT NULL, state TEXT NOT NULL, payload BLOB, digest TEXT, work INTEGER NOT NULL CHECK(work >= 0),
         UNIQUE(id,idx), FOREIGN KEY(parent,idx) REFERENCES jobs(id,idx) DEFERRABLE INITIALLY DEFERRED)''',
    'CREATE UNIQUE INDEX unique_root ON jobs(idx) WHERE stage = \'start\'',
    'CREATE UNIQUE INDEX unique_stage ON jobs(parent,stage) WHERE parent IS NOT NULL',
)
_TYPES = {'start': m.Placement, 'screen': m.ScreenResult, 'route': m.Layout,
          'validate': m.ValidationReport, 'refine': m.Placement}
_PARENTS = {'start': (), 'screen': ('start',), 'route': ('screen','refine'),
            'validate': ('route',), 'refine': ('screen','validate','route')}
_STATES = ('pending', 'done', 'rejected', 'blocked')
_STOPS = ('complete', 'wall_budget', 'attempt_budget', 'interrupted')


def _sha(payload):
    return sha256(payload).hexdigest()


def _verified(payload, digest, label):
    if (payload is None and digest is None) or (type(payload) is bytes and _sha(payload) == digest):
        return payload
    raise m.SchemaError(f'checkpoint {label} payload hash differs')


def _unpacked(blob, digest, label):
    """A stored job payload. The table holds it compressed; its digest is that of the canonical bytes."""
    try:
        payload = blob if blob is None else zlib.decompress(blob)
    except (TypeError, zlib.error) as error:
        raise m.SchemaError(f'checkpoint {label} payload hash differs') from error
    return _verified(payload, digest, label)


def _decode(kind, payload):
    value = codec.decode(kind, payload)
    if codec.canonical_bytes(value) != payload:
        raise m.SchemaError(f'checkpoint {kind.__name__} payload is not canonical')
    return value


def _payload(job):
    if job.stage not in _TYPES or job.state not in _STATES or type(job.work) is not int or job.work < 0:
        raise m.SchemaError(f'checkpoint job {job.id}: invalid stage, state or work')
    if job.state == 'pending':
        if job.payload is not None or job.work:
            raise m.SchemaError(f'checkpoint pending job {job.id} carries a result')
        return None
    if type(job.payload) is not bytes:
        raise m.SchemaError(f'checkpoint finished job {job.id} has no payload')
    kind = _TYPES[job.stage]
    if job.state != 'done':
        if job.stage in ('screen','validate'):
            # A complete negative screen/report has its own grade and witnesses.
            try:
                return _decode(kind, job.payload)
            except m.SchemaError:
                return _decode(m.Issue, job.payload)
        kind = m.Issue
    result = _decode(kind, job.payload)
    if isinstance(result, m.ScreenResult) and result.rejected:
        raise m.SchemaError(f'checkpoint done screen {job.id} claims rejection')
    return result


def _check_link(job, obj, parent, parent_obj, provenance, identity, config, config_hash):
    if type(job.start_index) is not int or job.start_index < 0:
        raise m.SchemaError(f'checkpoint job {job.id} has an invalid ancestor index')
    if job.stage == 'start':
        if job.parent_id is not None or (obj is not None and isinstance(obj, m.Placement)) != (provenance is not None):
            raise m.SchemaError(f'checkpoint start {job.id} has invalid provenance')
        if provenance is not None and _sha(job.payload) != provenance.start_sha256:
            raise m.ApprovalError(f'checkpoint start {job.id} differs from its recorded start hash')
    elif (parent is None or parent.start_index != job.start_index or parent.stage not in _PARENTS[job.stage] or
          not (parent.state == 'done' or job.stage == 'refine' and parent.state != 'pending') or provenance is None):
        raise m.SchemaError(f'checkpoint job {job.id} has an invalid parent or ancestor')
    if job.stage=='refine' and parent.stage=='screen' and (
            parent.state!='rejected' or not isinstance(parent_obj,m.ScreenResult) or not parent_obj.rejected):
        raise m.SchemaError(f'checkpoint repair {job.id} does not descend from a refused screen')
    if isinstance(obj, m.Layout):
        run = obj.run
        if (run.start != provenance or run.identity != identity or run.candidate_id != job.id or
            run.search_config_sha256 != config_hash or run.run_seed != config.seed or run.scenario_id != config.scenario_id):
            raise m.ApprovalError(f'checkpoint layout {job.id} has an invalid run identity')
        if parent.stage == 'refine':
            if obj.placement != parent_obj:
                raise m.ApprovalError(f'checkpoint refinement {job.id} has a different placement')
        elif _sha(codec.encode_placement(obj.placement)) != provenance.start_sha256:
            raise m.ApprovalError(f'checkpoint route {job.id} differs from its start placement')
    if isinstance(obj, m.ValidationReport) and (obj.identity != identity or
            not isinstance(parent_obj, m.Layout) or obj.layout_sha256 != codec.layout_sha256(parent_obj)):
        raise m.ApprovalError(f'checkpoint validation {job.id} does not bind its layout')


class _Store:
    def __init__(self, connection, identity, config, config_hash):
        self._connection = connection
        self._identity, self.config, self._config_hash = identity, config, config_hash
        self.stop = 'interrupted'

    def _frontier(self):
        row = self._connection.execute('SELECT next_index,runtime_s,stop FROM frontier WHERE singleton=1').fetchone()
        if row is None or not (type(row[0]) is int and 0 <= row[0] <= self.config.max_attempts and
                              isfinite(row[1]) and row[1] >= 0 and row[2] in _STOPS):
            raise m.SchemaError('checkpoint has an invalid frontier')
        return row

    def _read_job(self, row):
        id, index, parent, stage, state, payload, digest, work = row
        return JobRecord(id, index, parent, stage, state, _unpacked(payload,digest,id), work)

    def _root_provenance(self, index, payload, digest):
        if (payload := _verified(payload,digest,f'start {index}')) is None:
            return None
        record = _decode(StartProvenance, payload)
        if record.recipe.index != index or record.recipe.identity != self._identity:
            raise m.ApprovalError(f'checkpoint start {index} bears a different identity or index')
        return record

    def commit_batch(
        self, next_index: int, starts: tuple[StartProvenance, ...], jobs: tuple[JobRecord, ...], runtime_s: float,
    ) -> None:
        holds.require_clear()
        db = self._connection
        db.execute('BEGIN EXCLUSIVE')
        with db:
            previous, old_runtime, _ = self._frontier()
            if (type(next_index) is not int or not previous <= next_index <= self.config.max_attempts or
                    not isfinite(runtime_s) or runtime_s < old_runtime or self.stop not in _STOPS):
                raise m.SchemaError('checkpoint batch has an invalid next index, runtime or stop state')
            roots = sorted(job.start_index for job in jobs if job.stage == 'start' and job.start_index >= previous)
            if roots != list(range(previous,next_index)):
                raise m.SchemaError('checkpoint batch must advance a contiguous start frontier')
            db.executemany('INSERT INTO attempts(idx) VALUES (?)', ((idx,) for idx in roots))
            for item in sorted(starts,key=lambda p:p.recipe.index):
                idx = item.recipe.index
                data = codec.canonical_bytes(item)
                digest = _sha(data)
                self._root_provenance(idx,data,digest)
                updated = db.execute('UPDATE attempts SET provenance=?,provenance_hash=? WHERE idx=? AND provenance IS NULL',
                                     (data,digest,idx))
                if updated.rowcount != 1 or not any(j.stage=='start' and j.state=='done' and j.start_index==idx for j in jobs):
                    raise m.SchemaError(f'checkpoint start {idx} lacks a unique complete start job')
            batch = {}
            for job in sorted(jobs,key=lambda j:j.id):
                if job.id in batch:
                    raise m.SchemaError(f'duplicate checkpoint job {job.id}')
                obj = _payload(job)
                batch[job.id] = job, obj
                old = db.execute('SELECT idx,parent,stage,state FROM jobs WHERE id=?',(job.id,)).fetchone()
                if old is not None and (old != (job.start_index,job.parent_id,job.stage,'pending') or job.state == 'pending'):
                    raise m.SchemaError(f'checkpoint job {job.id} cannot change a final state or its lineage')
                blob,digest = (None,None) if job.payload is None else (zlib.compress(job.payload),_sha(job.payload))
                if old is None:
                    db.execute('INSERT INTO jobs VALUES (?,?,?,?,?,?,?,?)',
                               (job.id,job.start_index,job.parent_id,job.stage,job.state,blob,digest,job.work))
                else:
                    db.execute('UPDATE jobs SET state=?,payload=?,digest=?,work=? WHERE id=?',(job.state,blob,digest,job.work,job.id))
            for job,obj in batch.values():
                data = db.execute('SELECT provenance,provenance_hash FROM attempts WHERE idx=?',(job.start_index,)).fetchone()
                if data is None:
                    raise m.SchemaError(f'checkpoint job {job.id} has no start index')
                provenance = self._root_provenance(job.start_index,*data)
                if job.parent_id is None:
                    parent,parent_obj = None,None
                elif job.parent_id in batch:
                    parent,parent_obj = batch[job.parent_id]
                else:
                    row = db.execute('SELECT * FROM jobs WHERE id=?',(job.parent_id,)).fetchone()
                    parent = self._read_job(row) if row is not None else None
                    parent_obj = _payload(parent) if parent is not None else None
                _check_link(job,obj,parent,parent_obj,provenance,self._identity,self.config,self._config_hash)
            db.execute('UPDATE frontier SET next_index=?,runtime_s=?,stop=? WHERE singleton=1',
                       (next_index,runtime_s,self.stop))

    def families(self):
        """Each start in turn with all jobs that descend from it, decoded and checked against one another.

        A parent always shares its child's start, so nothing outside one family is needed to check it, and a
        caller that keeps only what it needs never holds the whole campaign in memory.
        """
        holds.require_clear()
        db = self._connection
        next_index, _, self.stop = self._frontier()
        members = {}
        for idx, id in db.execute('SELECT idx,id FROM jobs ORDER BY idx,id'):
            members.setdefault(idx,[]).append(id)
        attempts = db.execute('SELECT * FROM attempts ORDER BY idx').fetchall()
        if [idx for idx, _, _ in attempts] != list(range(next_index)):
            raise m.SchemaError('checkpoint has an inconsistent attempt frontier')
        if stray := members.keys()-range(next_index):
            raise m.SchemaError(f'checkpoint job {members[min(stray)][0]} has no start index')
        for idx, payload, digest in attempts:
            provenance, jobs = self._root_provenance(idx,payload,digest), {}
            for id in members.get(idx,()):
                job = self._read_job(db.execute('SELECT * FROM jobs WHERE id=?',(id,)).fetchone())
                jobs[id] = job, _payload(job)
            for id, (job, obj) in jobs.items():
                _check_link(job,obj,*jobs.get(job.parent_id,(None,None)),provenance,self._identity,self.config,self._config_hash)
                # Refinement links can repeat stages; a forged cyclic chain must not pass local link checks.
                current, path = job, {id}
                while current.stage != 'start':
                    current = jobs[current.parent_id][0]
                    if current.id in path:
                        raise m.SchemaError(f'checkpoint ancestry cycle at {current.id}')
                    path.add(current.id)
            if sum(job.stage == 'start' for job,_ in jobs.values()) != 1:
                raise m.SchemaError(f'checkpoint needs exactly one start job for start {idx}')
            yield provenance, tuple(jobs.values())

    def read_state(self) -> CheckpointState:
        holds.require_clear()
        next_index, runtime, _ = self._frontier()
        starts, jobs = [], []
        for provenance, family in self.families():
            starts.extend(() if provenance is None else (provenance,))
            jobs.extend(job for job, _ in family)
        return CheckpointState(self._identity,self.config,next_index,tuple(starts),tuple(sorted(jobs,key=lambda j:j.id)),runtime)

    def chain(self, id):
        """One route's recorded ancestry and verdict, checked like a full read without decoding the other candidates."""
        holds.require_clear()
        db = self._connection
        rows = []
        current = id
        while current is not None:
            row = db.execute('SELECT * FROM jobs WHERE id=?', (current,)).fetchone()
            if row is None or any(current == job.id for job, _ in rows):
                raise m.ApprovalError(f'checkpoint has no complete ancestry for {id}')
            job = self._read_job(row)
            rows.append((job, _payload(job)))
            current = job.parent_id
        row = db.execute("SELECT * FROM jobs WHERE parent=? AND stage='validate'", (id,)).fetchone()
        if row is not None:
            job = self._read_job(row)
            rows.insert(0, (job, _payload(job)))
        index = rows[-1][0].start_index
        data = db.execute('SELECT provenance,provenance_hash FROM attempts WHERE idx=?', (index,)).fetchone()
        if data is None:
            raise m.ApprovalError(f'checkpoint has no start {index}')
        provenance = self._root_provenance(index, *data)
        for (job, obj), (parent, parent_obj) in zip(rows, (*rows[1:], (None, None))):
            _check_link(job, obj, parent, parent_obj, provenance, self._identity, self.config, self._config_hash)
        return provenance, {job.id: (job, obj) for job, obj in rows}

    def close(self) -> None:
        self._connection.close()


def _open(path, identity, config, *, resume, snapshot=None, verify_snapshot=False):
    if resume and not path.is_file():
        raise FileNotFoundError(path)
    if not resume:
        # An existing database or unrelated file is never silently reused or truncated.
        path.open('xb').close()
    db = sqlite3.connect(path, timeout=0., isolation_level=None)
    ready = False
    try:
        db.execute('PRAGMA foreign_keys=ON')
        db.execute('PRAGMA trusted_schema=OFF')
        db.execute('PRAGMA locking_mode=EXCLUSIVE')
        db.execute('PRAGMA synchronous=FULL')
        db.execute('BEGIN EXCLUSIVE')
        with db:
            version, = db.execute('PRAGMA user_version').fetchone()
            identity_bytes = codec.canonical_bytes(identity)
            if resume:
                if version != 1:
                    raise m.SchemaError(f'unsupported checkpoint schema version {version}')
                header = db.execute('SELECT identity FROM header WHERE singleton=1').fetchone()
                if header is None or header[0] != identity_bytes:
                    raise m.ApprovalError('checkpoint identity differs from the current frozen run')
                config_blob, digest = db.execute('SELECT config,config_hash FROM header WHERE singleton=1').fetchone()
                recorded = _decode(SearchConfig,_verified(config_blob,digest,'configuration'))
                if config is not None and codec.canonical_bytes(config) != config_blob:
                    raise m.ApprovalError('checkpoint search configuration has changed')
                config = recorded
                if verify_snapshot:
                    blob, snapshot_hash = db.execute('SELECT snapshot,snapshot_hash FROM header WHERE singleton=1').fetchone()
                    if _verified(blob,snapshot_hash,'frozen snapshot') is None or blob != snapshot:
                        raise m.ApprovalError('checkpoint frozen input snapshot differs')
            else:
                for sql in _SCHEMA:
                    db.execute(sql)
                config_blob = codec.canonical_bytes(config)
                digest = _sha(config_blob)
                db.execute('PRAGMA user_version=1')
                db.execute('INSERT INTO header VALUES (1,?,?,?,?,?)',
                           (identity_bytes,config_blob,digest,snapshot,None if snapshot is None else _sha(snapshot)))
                db.execute("INSERT INTO frontier VALUES (1,0,0.0,'interrupted')")
        ready = True
        return _Store(db,identity,config,digest)
    finally:
        if not ready:
            db.close()


def open_run(path: Path, identity: RunIdentity, config: SearchConfig, *, resume: bool) -> Checkpoint:
    holds.require_clear()
    return _open(path,identity,config,resume=resume)

"""Read-only audit of a SerialTrace directory, using the live GNSS decoder."""
from collections import Counter
import csv
from decimal import InvalidOperation
import hashlib
import json
import math
from pathlib import Path
import re

from .protocol import ChecksumError, GnssDecoder
from .framing import MixedFramer


def distribution(values):
    values = sorted(x for x in values if x is not None and math.isfinite(x))
    if not values:
        return {"n": 0, "min": None, "median": None, "p95": None, "max": None}
    def quantile(q):
        at = (len(values)-1)*q;lo = int(at);hi = min(lo+1,len(values)-1)
        return values[lo] + (at-lo)*(values[hi]-values[lo])
    return dict(n=len(values), min=values[0], median=quantile(.5), p95=quantile(.95), max=values[-1])


def stream_stats(rows, kind):
    selected = [x for x in rows if x['kind'] == kind]
    stamped = [x for x in selected if x.get('stamp_ns') is not None]
    stamps = [x['stamp_ns'] for x in stamped]
    arrivals = [x['_received_ns'] for x in selected]
    unique = sorted(set(stamps))
    span = (unique[-1]-unique[0])/1e9 if len(unique)>1 else 0.
    return dict(messages=len(selected), valid=sum(bool(x.get('valid')) for x in selected),
                fixed=sum(bool(x.get('fixed')) for x in selected),
                fixed_fraction_among_decoded_messages=(sum(bool(x.get('fixed')) for x in selected)/len(selected) if selected else None),
                missing_measurement_stamp=len(selected)-len(stamped), unique_measurements=len(unique),
                duplicate_stamps=len(stamps)-len(unique), out_of_order=sum(b<a for a,b in zip(stamps,stamps[1:])),
                unique_measurement_rate_hz=((len(unique)-1)/span if span>0 else None),
                measurement_gap_s=distribution([(b-a)/1e9 for a,b in zip(unique,unique[1:])]),
                # Host read completion times, including startup and any batching.
                arrival_gap_s=distribution([(b-a)/1e9 for a,b in zip(arrivals,arrivals[1:])]),
                same_arrival_pairs=sum(b==a for a,b in zip(arrivals,arrivals[1:])),
                arrival_out_of_order=sum(b<a for a,b in zip(arrivals,arrivals[1:])),
                arrival_minus_measurement_s=distribution([(x['_received_ns']-x['stamp_ns'])/1e9 for x in stamped]))


def audit_trace(directory, leap_seconds=18):
    """Never modify source evidence; malformed byte/index metadata raises ValueError.

    This audits message integrity and stream quality, not absolute positioning accuracy
    or the full reference gate (which additionally requires installation/IMU checks).
    """
    folder = Path(directory).resolve();raw_path = folder/'raw.bin';index_path = folder/'chunks.jsonl'
    raw_size = raw_path.stat().st_size
    if raw_size > 64*1024*1024:
        raise ValueError('Trace exceeds the 64 MiB audit limit')
    entries = []
    for line in index_path.read_text(encoding='utf-8').splitlines():
        row = json.loads(line)
        if any(type(row.get(k)) is not int for k in ('received_ns','offset','size')) or row['size']<=0:
            raise ValueError('Invalid trace index entry')
        entries.append(row)
    offset = 0
    for row in entries:
        if row['offset'] != offset or row['offset']+row['size'] > raw_size:
            raise ValueError('Trace index has a gap, overlap, or exceeds raw bytes')
        offset += row['size']
    if offset != raw_size:
        raise ValueError('Trace index does not cover all raw bytes')
    summary_path = folder/'summary.json'
    summary = json.loads(summary_path.read_text(encoding='utf-8')) if summary_path.exists() else None
    decoder = GnssDecoder(leap_seconds);detail_decoder = GnssDecoder(leap_seconds)
    digest = hashlib.sha256();observations = [];errors = Counter();identifiers = Counter();examples = []
    framer=MixedFramer();wire_lines = 0;wire_checksums = 0;wire_malformed = 0
    def rejected(category, start, line, error=None):
        if len(examples)<20:
            examples.append(dict(category=category, offset=start, length=len(line), sha256=hashlib.sha256(line).hexdigest(),
                                 exception_type=type(error).__name__ if error else None,
                                 start_markers=line.count(b'$')+line.count(b'#')))
        errors[category] += 1
    with raw_path.open('rb') as raw:
        for entry in entries:
            data = raw.read(entry['size']);digest.update(data)
            accepted = decoder.feed(data)
            for row in accepted:
                row = dict(row);row.pop('raw',None);row['_received_ns']=entry['received_ns'];observations.append(row)
            for frame in framer.feed(data):
                start=frame['offset'];stripped=frame['raw'].rstrip(b'\r\n')
                if frame['kind']=='rtcm3':continue
                wire_lines += 1
                if frame['kind']=='error':
                    if frame['reason']=='rtcm_crc':
                        wire_checksums+=1;rejected('rtcm_crc',start,frame['raw'])
                    else:
                        wire_malformed+=1
                        category='non_ascii' if any(b>127 for b in frame['raw']) else frame['reason']
                        rejected(category,start,frame['raw'])
                    continue
                try:
                    text = stripped.decode('ascii')
                    match = re.match(r'[$#]([A-Za-z0-9_]{1,32})[,;]',text)
                    identifiers[match.group(1) if match else 'unrecognized'] += 1
                    detail_decoder.decode(text)
                except ChecksumError as exc:
                    wire_checksums += 1;rejected('checksum',start,stripped,exc)
                except (ValueError,IndexError,InvalidOperation,csv.Error) as exc:
                    wire_malformed += 1;rejected('non_ascii' if isinstance(exc,UnicodeDecodeError) else 'format_or_field',start,stripped,exc)
    pending=framer.buffer
    actual_hash = digest.hexdigest();integrity_errors = [];warnings = []
    if summary is None:warnings.append('capture_not_finalized')
    else:
        if summary.get('sha256') != actual_hash:integrity_errors.append('raw_sha256_mismatch')
        if summary.get('bytes') != raw_size:integrity_errors.append('recorded_byte_count_mismatch')
        if summary.get('error'):integrity_errors.append('capture_io_error')
        if summary.get('truncated'):warnings.append('capture_truncated_at_configured_limit')
    regressions = sum(b['received_ns']<a['received_ns'] for a,b in zip(entries,entries[1:]))
    if regressions:warnings.append('arrival_clock_regression')
    if pending:warnings.append('incomplete_final_line')
    counters = dict(checksum_failures=decoder.checksum_failures, malformed_messages=decoder.malformed_messages, valid_messages=decoder.valid_messages)
    if wire_checksums != decoder.checksum_failures or wire_malformed != decoder.malformed_messages:
        integrity_errors.append('diagnostic_classification_disagrees_with_live_decoder')
    recorded = summary.get('decoder_counters',{}) if summary else {}
    counter_comparison = {key:(recorded[key]==value) for key,value in counters.items() if key in recorded}
    if summary and not summary.get('truncated') and any(not v for v in counter_comparison.values()):
        warnings.append('recorded_decoder_counter_mismatch_possible_reconnect_or_configuration_difference')
    fix_stats = stream_stats(observations,'fix');heading_stats = stream_stats(observations,'heading')
    pf = {x['stamp_ns'] for x in observations if x['kind']=='fix' and x.get('fixed') and x.get('stamp_ns') is not None}
    hf = {x['stamp_ns'] for x in observations if x['kind']=='heading' and x.get('fixed') and x.get('stamp_ns') is not None}
    span_s = ((entries[-1]['received_ns']-entries[0]['received_ns'])/1e9 if len(entries)>1 else None)
    headings = [x for x in observations if x['kind']=='heading']
    return dict(schema_version=2, framing_version=2, rtcm3_binary=framer.summary(), source_directory=str(folder), source_sha256=actual_hash,
                integrity=dict(ok=not integrity_errors, finalized=summary is not None, errors=integrity_errors,warnings=warnings,
                               bytes=raw_size,chunks=len(entries),arrival_clock_regressions=regressions,unparsed_final_bytes=len(pending)),
                duration_s=span_s, wire_complete_nonempty_lines=wire_lines, wire_identifiers=dict(identifiers),
                decoder_counters=counters, recorded_counter_matches=counter_comparison,
                rejected_line_categories=dict(errors), rejected_examples=examples,
                position=fix_stats, heading=heading_stats,
                heading_solution_types=dict(Counter(x.get('position_type','unknown') for x in headings)),
                baseline_length_m=distribution([x.get('baseline_length') for x in headings if x.get('valid')]),
                heading_reported_std_deg=distribution([math.degrees(math.sqrt(x['heading_variance'])) for x in headings if math.isfinite(x.get('heading_variance',math.nan)) and x['heading_variance']>=0]),
                fixed_exact_timestamp_pairs=len(pf&hf),
                scope='Read-only byte/stream audit. Fixed fraction is among decoded messages, not wall-time availability. No absolute accuracy or full reference-ready claim; coordinates and raw sentences omitted.')


def chinese_report(report):
    p,h = report['position'],report['heading']
    def fmt(v):return '无可用值' if v is None else f'{v:.3f}'
    errors = report['decoder_counters'];i = report['integrity']
    return '\n'.join([
        '# RTK原始报文审计','',
        f"证据完整性：{'通过' if i['ok'] else '未通过'}；采集收尾：{'已完成' if i['finalized'] else '缺少收尾记录'}。",
        f"字节数：{i['bytes']}；采集时长：{fmt(report['duration_s'])}秒；SHA256：{report['source_sha256']}。",'',
        f"校验错误：{errors['checksum_failures']}；格式／字段异常：{errors['malformed_messages']}。",
        f"合法RTCM3二进制帧：{report.get('rtcm3_binary',{}).get('valid_frames',0)}；二进制CRC异常：{report.get('rtcm3_binary',{}).get('crc_failures',0)}。",
        f"位置固定：{p['fixed']}/{p['messages']}条；定向固定：{h['fixed']}/{h['messages']}条。",
        f"位置唯一测量频率：{fmt(p['unique_measurement_rate_hz'])}Hz；定向：{fmt(h['unique_measurement_rate_hz'])}Hz。",
        f"位置最大测量间隔：{fmt(p['measurement_gap_s']['max'])}秒；定向：{fmt(h['measurement_gap_s']['max'])}秒。",
        f"主机最大接收间隔（含启动）：位置{fmt(p.get('arrival_gap_s',{}).get('max'))}秒；定向{fmt(h.get('arrival_gap_s',{}).get('max'))}秒。",
        f"接收时刻相同的连续消息：位置{p.get('same_arrival_pairs','未统计')}对；定向{h.get('same_arrival_pairs','未统计')}对。",
        '测量间隔按卫星时间戳统计；接收间隔按主机读到完整报文的时刻统计，两者不可混用。统计包含启动切频阶段。',
        f"位置与定向固定且时间戳完全相同：{report['fixed_exact_timestamp_pairs']}对。",'',
        '固定比例只针对解码得到的消息，不代表整段时间的可用率；静态波动和接收机标准差也不是绝对精度证明。',
        '该审计未代替外参、基线、IMU姿态等完整参考条件检查；未启用任何定位或控制算法。',
        '异常样例仅记录字节偏移、类型及哈希，未把错误帧恢复为观测，也不输出坐标或原始语句。',
        f"完整性问题：{', '.join(i['errors']) or '无'}；提示：{', '.join(i['warnings']) or '无'}。",''
    ])

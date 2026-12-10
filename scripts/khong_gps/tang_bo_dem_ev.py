#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Tang lich su IMU cho EV tre tren PX4 v1.14.3 SITL, co sao luu/hoan tac.

--apply: sao luu, them san buffer 300ms khi EV bat, build px4_sitl_default.
--verify: chi doc native de kiem tra fusion horizon sau khoi dong lai.
--restore manifest.json: hoan tac dung ban da sao luu, build lai.
Khong doi timestamp phep do, tham so GPS, nguong rejection hay timeout EV.
"""
import argparse
import datetime
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile


SOURCE = Path('src/modules/ekf2/EKF/estimator_interface.cpp')
MARKER = 'UAV_EV_BUFFER_FLOOR_300MS'
ANCHOR = '\t\tmax_time_delay_ms = math::max(_params.ev_delay_ms, max_time_delay_ms);'
EXTRA = ('\t\t// ' + MARKER + ': retain IMU history for timestamped EV transport jitter.\n'
         '\t\tmax_time_delay_ms = math::max(300.f, max_time_delay_ms);')
IMU_OLD = '\t_imu_buffer_length = math::max(2, (int)ceilf(max_time_delay_ms / filter_update_period_ms));'
IMU_NEW = '\t_imu_buffer_length = math::min(255, math::max(2, (int)ceilf(max_time_delay_ms / filter_update_period_ms)));'
OBS_OLD = '\t_obs_buffer_length = roundf(ekf_delay_ms / filter_update_period_ms);'
OBS_NEW = ('\t_obs_buffer_length = math::min((int)roundf(ekf_delay_ms / filter_update_period_ms), '
           '(int)_imu_buffer_length);')


def digest(data):
    return hashlib.sha256(data).hexdigest()


def patch_text(text):
    newline = '\r\n' if '\r\n' in text else '\n'
    anchor = ANCHOR.replace('\n', newline)
    addition = EXTRA.replace('\n', newline)
    start = text.find('bool EstimatorInterface::initialise_interface(uint64_t timestamp)')
    end = text.find('const float filter_update_period_ms', start)
    if start < 0 or end < 0 or text.count(anchor) != 1:
        raise ValueError('Ma nguon khong khop PX4 v1.14.3; khong tu sua')
    block = text[start:end]
    if ('#if defined(CONFIG_EKF2_EXTERNAL_VISION)' not in block
            or 'if (_params.ev_ctrl > 0)' not in block or anchor not in block):
        raise ValueError('Khong xac nhan duoc vi tri buffer EV')
    if MARKER in text:
        if (text.count(MARKER) != 1 or anchor + newline + addition not in block
                or text.count(IMU_NEW) != 1 or text.count(OBS_NEW) != 1):
            raise ValueError('Da co ban sua khac; khong ghi de')
        return text
    if text.count(IMU_OLD) != 1 or text.count(OBS_OLD) != 1:
        raise ValueError('Cach cap phat buffer khong khop v1.14.3; khong tu sua')
    # Cac bien buffer la uint8_t. Clamp truoc khi gan de tranh tran so
    # neu EKF2_PREDICT_US duoc cau hinh rat nho.
    return (text.replace(anchor, anchor + newline + addition, 1)
            .replace(IMU_OLD, IMU_NEW, 1).replace(OBS_OLD, OBS_NEW, 1))


def atomic_write(path, data):
    mode = path.stat().st_mode
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(dir=str(path.parent), suffix='.uav_tmp', delete=False) as f:
            temporary = Path(f.name)
            f.write(data)
            f.flush()
            os.fsync(f.fileno())
        os.chmod(str(temporary), mode)
        os.replace(str(temporary), str(path))
    finally:
        if temporary is not None and temporary.exists():
            temporary.unlink()


def running_px4(repo):
    expected = (repo / 'build/px4_sitl_default/bin/px4').resolve()
    found = []
    for process in Path('/proc').glob('[0-9]*'):
        try:
            argv = (process / 'cmdline').read_bytes().split(b'\0')
            executable = os.readlink(str(process / 'exe')).replace(' (deleted)', '')
            if (argv and Path(os.fsdecode(argv[0])).name == 'px4'
                    and Path(executable).resolve() == expected):
                found.append(process.name)
        except OSError:
            continue
    return found


def require_stopped(repo):
    pids = running_px4(repo)
    if pids:
        raise RuntimeError('PX4 con dang chay (PID ' + ', '.join(pids) + '). '
                           'Ha canh/disarm, dung launch PX4 bang Ctrl+C truoc khi sua/build.')


def install(repo, backups, version, guard=require_stopped):
    if not re.match(r'^v1\.14\.3(?:$|[-+])', version):
        raise ValueError('Chi ho tro PX4 v1.14.3; dang co: ' + version)
    guard(repo)
    source = repo / SOURCE
    original = source.read_bytes()
    modified = patch_text(original.decode('utf-8')).encode('utf-8')
    if modified == original:
        return None
    folder = backups / ('sao_luu_bo_dem_ev_' + datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    folder.mkdir(parents=True, exist_ok=False)
    backup = folder / 'estimator_interface.cpp.original'
    shutil.copy2(str(source), str(backup))
    if backup.read_bytes() != original:
        raise RuntimeError('Sao luu khong khop; chua sua nguon')
    manifest = folder / 'manifest.json'
    data = dict(repo=str(repo.resolve()), source=str(SOURCE), version=version,
                backup=backup.name, before_sha256=digest(original), after_sha256=digest(modified),
                ev_buffer_floor_ms=300, build_success=False)
    manifest.write_text(json.dumps(data, indent=2), encoding='utf-8')
    guard(repo)
    if source.read_bytes() != original:
        raise RuntimeError('Nguon thay doi trong luc sao luu; khong ghi de')
    atomic_write(source, modified)
    return manifest


def restore(repo, manifest, guard=require_stopped):
    guard(repo)
    data = json.loads(manifest.read_text(encoding='utf-8'))
    if Path(data['repo']).resolve() != repo.resolve() or data['source'] != str(SOURCE):
        raise ValueError('Sao luu khong thuoc dung repo/tep nguon nay')
    # Chi doc backup cung thu muc, khong nhan duong dan tu do trong manifest.
    original = (manifest.parent / 'estimator_interface.cpp.original').read_bytes()
    if digest(original) != data['before_sha256']:
        raise ValueError('Backup khong khop SHA256; khong hoan tac')
    source = repo / SOURCE
    if digest(source.read_bytes()) != data['after_sha256']:
        raise ValueError('Nguon da duoc sua them; khong ghi de thay doi khac')
    atomic_write(source, original)


def native_command(repo, module, *args):
    executable = repo / 'build/px4_sitl_default/bin' / ('px4-' + module)
    return subprocess.run([str(executable), *args], check=True, timeout=5,
                          stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True).stdout


def native_horizon_ms(text):
    def integer(key):
        values = re.findall(r'^\s+' + key + r':\s+(\d+)', text, re.M)
        if len(values) != 1 or int(values[0]) <= 0:
            raise ValueError('Chua co timestamp native hop le: ' + key)
        return int(values[0])
    horizon = (integer('timestamp') - integer('timestamp_sample')) / 1000.0
    if not 0 < horizon < 1000:
        raise ValueError('Fusion horizon native bat thuong')
    return horizon


def verify(repo):
    selector = native_command(repo, 'listener', 'estimator_selector_status', '-n', '1')
    values = re.findall(r'^\s+primary_instance:\s+(\d+)', selector, re.M)
    if len(values) != 1:
        raise ValueError('Chua doc duoc primary EKF')
    text = native_command(repo, 'listener', 'estimator_status_flags', '-i', values[0], '-n', '1')
    age = re.search(r'timestamp:\s+\d+\s+\(([0-9.eE+-]+) seconds ago\)', text)
    if age is None or not 0 <= float(age.group(1)) <= 2.5:
        raise ValueError('Flags native chua moi; doi PX4 khoi dong xong')
    horizon = native_horizon_ms(text)
    print('FUSION HORIZON NATIVE: %.1f ms' % horizon, flush=True)
    for name in ('EKF2_EV_CTRL', 'EKF2_GPS_CTRL', 'EKF2_HGT_REF'):
        print(name + ': ' + native_command(repo, 'param', 'show', '-q', name).strip(), flush=True)
    if horizon < 150:
        raise RuntimeError('Chua thay buffer moi trong PX4 dang chay; chua bay thu')
    print('DA THAY HORIZON LON HON. Day chi la kiem tra bo dem, chua chung minh bay khong GPS.', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--apply', action='store_true')
    group.add_argument('--verify', action='store_true')
    group.add_argument('--restore', type=Path)
    args = parser.parse_args()
    manifest = None
    try:
        if not sys.platform.startswith('linux'):
            raise RuntimeError('Chay tep nay trong Ubuntu, khong chay tren Windows')
        repo = (Path.home() / 'PX4-Autopilot').resolve()
        source = repo / SOURCE
        if not source.is_file() or repo not in source.resolve().parents:
            raise RuntimeError('Khong tim thay dung tep nguon PX4 trong repo')
        version = subprocess.run(['git', '-C', str(repo), 'describe', '--tags', '--always', '--dirty'],
                                 check=True, stdout=subprocess.PIPE, text=True, timeout=10).stdout.strip()
        print('PX4 SOURCE:', version, flush=True)
        if args.verify:
            verify(repo)
            return 0
        if args.restore:
            restore(repo, args.restore.expanduser().resolve())
            print('DA HOAN TAC NGUON. DANG BUILD LAI SITL...', flush=True)
        elif args.apply:
            manifest = install(repo, Path.home() / 'uav_kiem_chung', version)
            if manifest:
                print('SAO LUU:', manifest, flush=True)
                print('DA THEM SAN BUFFER 300ms CHO EV. DANG BUILD SITL...', flush=True)
            else:
                print('DA CO BAN SUA. DANG BUILD SITL...', flush=True)
        else:
            patch_text(source.read_bytes().decode('utf-8'))
            print('BO DEM:', 'DA SUA' if MARKER in source.read_text() else 'CHUA SUA', flush=True)
            print('CHI DOC. --apply se sao luu, sua nguon va build px4_sitl_default.', flush=True)
            return 0
        require_stopped(repo)
        subprocess.run(['make', 'px4_sitl_default'], cwd=str(repo), check=True)
        if manifest:
            data = json.loads(manifest.read_text(encoding='utf-8'))
            data['build_success'] = True
            manifest.write_text(json.dumps(data, indent=2), encoding='utf-8')
        if args.restore:
            print('DA HOAN TAC VA BUILD THANH CONG. Co the khoi dong lai SITL cu.', flush=True)
        else:
            print('BUILD THANH CONG. Khoi dong lai bang mo_phong_dong_ho_chung.sh, roi chay --verify.', flush=True)
        return 0
    except Exception as exc:
        print('CHUA HOAN THANH:', str(exc), flush=True)
        if manifest:
            print('SAO LUU:', manifest, flush=True)
            print('HOAN TAC: python3 ~/uav_kiem_chung/tang_bo_dem_ev.py --restore "' + str(manifest) + '"', flush=True)
        return 2


if __name__ == '__main__':
    sys.exit(main())

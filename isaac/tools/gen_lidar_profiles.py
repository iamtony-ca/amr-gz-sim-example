#!/usr/bin/env python3
"""RTX 라이다(OmniLidar) 프로파일 생성기 — isaac_fleet_ws 사본 (Kit 불필요, Isaac 의 pxr 만 씀).

출처: prev_sim isaac/tools/gen_lidar_profiles.py (sha256 0518c543b9184fbf34dd55d8a2494f91d69fb304a59eb3d6cb9d728b93b9637d,
v2_ws/src/prev_sim, 읽기 전용) 를 복사해 고쳤다. 바꾼 것:
  - 출력 폴더 = 이 사본 기준 isaac/assets/sensors (prev_sim 안에 쓰지 않음)
  - 프로파일 nanoScan3_a541 추가 (스캔 A = gz 기준선 541 빔 ±2.31 rad, 두 라이다 공통)
  - --only 로 일부만 생성/검사. 실행은 Isaac 의 pxr:  source tools/pxr_env.sh; $PXR_PY tools/gen_lidar_profiles.py
  - nanoScan3_front/back (스캔 B) 은 prev_sim 의 생성 결과와 바이트 단위로 같게 만든다 (--check 로 확인).
주기(scanRateBaseHz/patternFiringRateHz/reportRateBaseHz/tickRate)는 run_fleet.py 가 로봇 stage 에서 덮어쓴다(--lidar rtx).

--- 원문 설명 (prev_sim) ---
SICK nanoScan3 RTX 라이다 프로파일(OmniLidar .usda)을 필드 각도 범위로 잘라 만든다 (usd-core, Isaac 불필요).

필드 드라이버 설정 mobile_robot_lidar.yaml: front ±2.3 rad, back ±2.33 rad (00_cross_check.md §1-7).
공식 에셋 /Isaac/Sensors/SICK/nanoScan3/profiles/SICK_nanoScan3_Lidar.usd (6.2) 는 ±137.5°(±2.40 rad),
1651 rays, 33 Hz, SOLID_STATE 다. 여기서는 공식 프로파일의 스칼라 속성을 그대로 두고 다음만 바꾼다.

  - emitterState:s001 azimuthDeg/elevationDeg/channelId/fireTimeNs: N 개 빔, +θ → −θ (공식과 같은 내림차순),
    N = gz 계약과 같은 1551(front) / 1571(back) → 각 분해능 0.1701°
  - numberOfChannels / numberOfEmitters / numRaysPerLine = N
  - scanRateBaseHz = patternFiringRateHz = reportRateBaseHz = tickRate = rate (기본 30 Hz = gz 계약,
    render 60 Hz 의 정수 분주. 6.2 규칙: tickRate == scanRateBaseHz)
  - nearRangeM 0.10 (sick 드라이버 range_min, 통합 G11), farRangeM 40 (공식/gz 와 같음)

ROS2RtxLidarHelper(type=laser_scan) 는 SOLID_STATE 이면 azimuthDeg 의 min/max 로 angle_min/max 를 정한다
(OgnROS2RtxLidarHelper.py v6.2.0 _read_laser_scan_metadata) → LaserScan angle_min/max = ∓θ.

사용:
  .venv/bin/python -I isaac/tools/gen_lidar_profiles.py                    # 내장 속성표(공식 6.2 덤프)로 생성
  .venv/bin/python -I isaac/tools/gen_lidar_profiles.py --official <SICK_nanoScan3_Lidar.usd>   # 공식 파일에서 복사
  ... --check   # 재생성 결과가 디스크 파일과 같은지 확인
"""
import argparse
import math
import os
import sys

from pxr import Sdf, Usd, UsdGeom, Vt

HERE = os.path.dirname(os.path.abspath(__file__))
ISAAC_DIR = os.path.dirname(HERE)
OUT_DIR = os.path.join(ISAAC_DIR, 'assets', 'sensors')
OFFICIAL_URL = ('https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/6.2/Isaac/'
                'Sensors/SICK/nanoScan3/profiles/SICK_nanoScan3_Lidar.usd')

PROFILES = {
    # name: (half angle [rad], rays) - gz sensors.xacro 와 같음
    'nanoScan3_front': (2.30, 1551),
    'nanoScan3_back': (2.33, 1571),
    # isaac_fleet_ws: 스캔 A (gz 하네스 mobile_robot_gz.urdf.xacro gpu_lidar 541 samples, min/max_angle +-2.31)
    'nanoScan3_a541': (2.31, 541),
}
NOTES = {'nanoScan3_a541': 'isaac_fleet_ws scan A: nanoScan3 profile with the gz baseline pattern (541 rays +-2.31 rad)'}
FIRE_DT_NS = 13903          # 공식 프로파일의 빔 간 발사 간격
P = 'omni:sensor:Core:'
ES = P + 'emitterState:s001:'

# 공식 6.2 SICK_nanoScan3_Lidar.usd /OmniLidar 의 스칼라 속성 (2026-11-04 usd-core 덤프). (type, value)
BUILTIN = {
    P + 'aspectRatio': ('float', 1.0), P + 'auxOutputType': ('token', 'NONE'), P + 'avgPowerW': ('float', 0.0128),
    P + 'azimuthErrorMean': ('float', 0.0), P + 'azimuthErrorStd': ('float', 0.0),
    P + 'beamWaistHorM': ('float', 0.002), P + 'beamWaistVerM': ('float', 0.002),
    P + 'bitDepthResolution': ('float', 65536.0), P + 'calibrationGain': ('float', 40.0),
    P + 'customFrameOfReferenceTrafo': ('float[]', [0.0] * 6),
    P + 'divergenceHorDeg': ('float', 0.0), P + 'divergenceVerDeg': ('float', 0.0),
    P + 'effectiveApertureSizeM': ('float', 0.01), P + 'elementsCoordsType': ('token', 'SPHERICAL'),
    P + 'elevationErrorMean': ('float', 0.0), P + 'elevationErrorStd': ('float', 0.0),
    ES + 'bank': ('uint[]', []), ES + 'distanceCorrectionM': ('float[]', []), ES + 'focalDistM': ('float[]', []),
    ES + 'focalSlope': ('float[]', []), ES + 'horOffsetM': ('float[]', []), ES + 'isROIState': ('bool', False),
    ES + 'rangeId': ('uint[]', []), ES + 'reportRateDiv': ('float[]', []), ES + 'roi': ('bool[]', []),
    ES + 'vertOffsetM': ('float[]', []),
    P + 'emitterStatesFile': ('string', ''), P + 'farRangeM': ('float', 40.0), P + 'focusDistM': ('float', 0.15),
    P + 'intensityMappingDecoding': ('float[]', []), P + 'intensityMappingEncoding': ('float[]', []),
    P + 'intensityMappingType': ('token', 'LINEAR'), P + 'intensityProcessing': ('token', 'NORMALIZATION'),
    P + 'intensityScalePercent': ('float', 255.0), P + 'maxAzimuthROI': ('float', 400.0),
    P + 'maxReturns': ('uint', 1), P + 'minAzimuthROI': ('float', 400.0), P + 'minDistBetweenEchosM': ('float', 0.4),
    P + 'minReflectance': ('float', 0.02), P + 'minReflectionRangeM': ('float', 200.0), P + 'Msquared': ('float', 1.4),
    P + 'nearRangeM': ('float', 0.05), P + 'numLines': ('uint', 1),
    P + 'originErrorMean': ('float[]', [0.0, 0.0, 0.0]), P + 'originErrorStd': ('float[]', [0.0, 0.0, 0.0]),
    P + 'outputFrameOfReference': ('token', 'SENSOR'), P + 'outputMotionCompensationState': ('token', 'NONCOMPENSATED'),
    P + 'pixelPitch': ('float', 40.0), P + 'pulseTimeNs': ('uint', 4), P + 'quantumEfficiency': ('float', 0.9),
    P + 'rangeAccuracyM': ('float', 0.001), P + 'rangeCount': ('uint', 0), P + 'rangeOffsetM': ('float', 0.0),
    P + 'rangeResolutionM': ('float', 0.001), P + 'rangesMaxM': ('float[]', []), P + 'rangesMinM': ('float[]', []),
    P + 'rayType': ('token', 'IDEALIZED'), P + 'reflectionPowerFraction': ('float', 0.5),
    P + 'rotationDirection': ('token', 'CCW'), P + 'scanType': ('token', 'SOLID_STATE'),
    P + 'skipDroppingInvalidPoints': ('bool', False), P + 'startAzimuthOffsetDeg': ('float', 0.0),
    P + 'stateResolutionStep': ('uint', 1), P + 'transmissionPowerFraction': ('float', 1.0),
    P + 'validEndAzimuthDeg': ('float', 360.0), P + 'validStartAzimuthDeg': ('float', 0.0),
    P + 'waveLengthNm': ('float', 903.0),
    'omni:sensor:encryption:params': ('uchar[]', []), 'omni:sensor:marketName': ('string', 'nanoScan3'),
    'omni:sensor:modelName': ('string', 'LidarCore'), 'omni:sensor:modelVendor': ('string', 'SICK'),
    'omni:sensor:modelVersion': ('string', '0.0.0'),
}
TYPE_NAMES = {'float': Sdf.ValueTypeNames.Float, 'float[]': Sdf.ValueTypeNames.FloatArray,
              'uint': Sdf.ValueTypeNames.UInt, 'uint[]': Sdf.ValueTypeNames.UIntArray,
              'bool': Sdf.ValueTypeNames.Bool, 'bool[]': Sdf.ValueTypeNames.BoolArray,
              'token': Sdf.ValueTypeNames.Token, 'string': Sdf.ValueTypeNames.String,
              'uchar[]': Sdf.ValueTypeNames.UCharArray}


def read_official(path):
    st = Usd.Stage.Open(path)
    prim = st.GetPrimAtPath('/OmniLidar')
    if not prim:
        raise SystemExit('%s has no /OmniLidar' % path)
    attrs = {}
    for a in prim.GetAttributes():
        tn = str(a.GetTypeName())
        if tn not in TYPE_NAMES:
            continue
        v = a.Get()
        attrs[a.GetName()] = (tn, list(v) if hasattr(v, '__len__') and not isinstance(v, str) else v)
    return attrs


def build(name, half_angle, rays, rate_hz, near, far, base_attrs, source, note=None):
    layer = Sdf.Layer.CreateAnonymous(name + '.usda')
    stage = Usd.Stage.Open(layer)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    prim = stage.DefinePrim('/OmniLidar', 'OmniLidar')
    stage.SetDefaultPrim(prim)
    prim.SetMetadata('apiSchemas', Sdf.TokenListOp.CreateExplicit(['OmniSensorGenericLidarCoreAPI']))
    deg = math.degrees(half_angle)
    az = [deg - i * (2.0 * deg) / (rays - 1) for i in range(rays)]
    attrs = dict(base_attrs)
    attrs.update({
        ES + 'azimuthDeg': ('float[]', az),
        ES + 'elevationDeg': ('float[]', [0.0] * rays),
        ES + 'channelId': ('uint[]', list(range(1, rays + 1))),
        ES + 'fireTimeNs': ('uint[]', [i * FIRE_DT_NS for i in range(rays)]),
        P + 'numberOfChannels': ('uint', rays), P + 'numberOfEmitters': ('uint', rays),
        P + 'numRaysPerLine': ('uint[]', [rays]),
        P + 'scanRateBaseHz': ('uint', int(rate_hz)), P + 'patternFiringRateHz': ('uint', int(rate_hz)),
        P + 'reportRateBaseHz': ('uint', int(rate_hz)), 'omni:sensor:tickRate': ('float', float(rate_hz)),
        P + 'nearRangeM': ('float', near), P + 'farRangeM': ('float', far),
    })
    for k in sorted(attrs):
        tn, v = attrs[k]
        a = prim.CreateAttribute(k, TYPE_NAMES[tn], custom=False)
        if tn.endswith('[]'):
            arr_t = {'float[]': Vt.FloatArray, 'uint[]': Vt.UIntArray, 'bool[]': Vt.BoolArray,
                     'uchar[]': Vt.UCharArray}[tn]
            a.Set(arr_t(list(v)))
        else:
            a.Set(v)
    layer.customLayerData = {
        'prev_sim': {
            'generator': 'isaac/tools/gen_lidar_profiles.py',
            'source': source,
            'half_angle_rad': float(half_angle), 'rays': int(rays), 'rate_hz': float(rate_hz),
            'note': note or 'SICK nanoScan3 profile cropped to the field driver range (mobile_robot_lidar.yaml)',
        }
    }
    layer.documentation = ('GENERATED by prev_sim isaac/tools/gen_lidar_profiles.py - do not edit. '
                           'nanoScan3 %s: +-%.3f rad, %d rays, %g Hz' % (name, half_angle, rays, rate_hz))
    return layer.ExportToString()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--official', help='local copy of the official SICK_nanoScan3_Lidar.usd (%s)' % OFFICIAL_URL)
    ap.add_argument('--rate', type=float, default=30.0)
    ap.add_argument('--near', type=float, default=0.10)
    ap.add_argument('--far', type=float, default=40.0)
    ap.add_argument('--out', default=OUT_DIR)
    ap.add_argument('--check', action='store_true')
    ap.add_argument('--only', default=None, help='comma list of profile names (default all: %s)' % ','.join(PROFILES))
    a = ap.parse_args(argv)
    if a.official:
        base = read_official(a.official)
        for k in list(base):
            if k.startswith(ES) and k.split(':')[-1] in ('azimuthDeg', 'elevationDeg', 'channelId', 'fireTimeNs'):
                del base[k]
        source = 'official file %s' % os.path.basename(a.official)
    else:
        base = dict(BUILTIN)
        source = 'builtin table = official 6.2 %s' % OFFICIAL_URL
    os.makedirs(a.out, exist_ok=True)
    bad = 0
    names = a.only.split(',') if a.only else list(PROFILES)
    for name in names:
        half, rays = PROFILES[name]
        text = build(name, half, rays, a.rate, a.near, a.far, base, source, NOTES.get(name))
        path = os.path.join(a.out, name + '.usda')
        if a.check:
            same = os.path.isfile(path) and open(path).read() == text
            print('%s %s' % ('OK  ' if same else 'DIFF', path))
            bad += 0 if same else 1
        else:
            with open(path, 'w') as f:
                f.write(text)
            print('wrote %s (+-%.2f rad, %d rays, %g Hz)' % (path, half, rays, a.rate))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())

"""RPP 반영 전의 팀 nav2.yaml 사본에 단계별 변경 값을 겹쳐 Nav2에 넣을 파일 하나를 만든다. 원본은 읽기만 한다.

입력: 단계 이름(configs/<이름>.yaml). 예: A B C
출력: --out으로 정한 파일. 넣지 않으면 runtime/logs/rpp_tuning/nav2_<단계>.yaml (Git 제외 폴더)
실행: /usr/bin/python3 build_config.py A B
"""
import argparse
import pathlib

import yaml

# 이 도구가 있는 실험 폴더와 저장소 최상위 폴더
EXP = pathlib.Path(__file__).resolve().parents[1]
REPO = EXP.parents[1]
# 모든 단계의 기준. 팀 nav2.yaml에는 이미 E가 들어가서, 반영 전 사본을 쓴다
BASE = EXP / "configs/base_nav2.yaml"
# E는 새 값을 따로 적지 않고 앞 단계를 모두 합친 것이다
GROUPS = {'E': ['A', 'B', 'C', 'D']}


def merge(base, new):
    """new의 값을 base에 덮어쓴다. plugin이 바뀐 묶음은 옛 값이 섞이지 않게 통째로 바꾼다."""
    for key, value in new.items():
        # 양쪽 모두 묶음이고 같은 plugin이면 안쪽까지 차례로 합친다
        same = value.get('plugin', None) in (None, base.get(key, {}).get('plugin')) \
            if isinstance(value, dict) and isinstance(base.get(key), dict) else False
        if same:
            merge(base[key], value)
        else:
            base[key] = value
    return base


def build(layers):
    """기준 설정에 layers를 순서대로 겹친 설정(dict)을 반환한다."""
    config = yaml.safe_load(BASE.read_text(encoding='utf-8'))
    for name in [n for layer in layers for n in GROUPS.get(layer, [layer])]:
        merge(config, yaml.safe_load((EXP / 'configs' / f'{name}.yaml').read_text(encoding='utf-8')))
    # Behavior Tree는 저장소 최상위 폴더 기준으로 적었으므로 Nav2가 찾을 수 있는 전체 경로로 바꾼다
    bt = config['bt_navigator']['ros__parameters']
    if 'default_nav_to_pose_bt_xml' in bt:
        path = REPO / bt['default_nav_to_pose_bt_xml']
        if not path.is_file():
            raise SystemExit(f'Behavior Tree 파일이 없습니다: {path}')
        bt['default_nav_to_pose_bt_xml'] = str(path)
    return config


if __name__ == '__main__':
    # 명령에서 단계 이름과 저장 위치를 읽는다
    parser = argparse.ArgumentParser()
    parser.add_argument('layers', nargs='+')
    parser.add_argument('--out', type=pathlib.Path)
    args = parser.parse_args()
    out = args.out or REPO / 'runtime/logs/rpp_tuning' / f"nav2_{'_'.join(args.layers)}.yaml"
    out.parent.mkdir(parents=True, exist_ok=True)
    # 자동으로 만든 파일임을 첫 줄에 남긴다
    text = f"# 자동 생성: {' + '.join(args.layers)}. 직접 수정하지 말고 configs/를 고친 뒤 다시 만든다.\n"
    out.write_text(text + yaml.safe_dump(build(args.layers), allow_unicode=True, sort_keys=False), encoding='utf-8')
    print(out)

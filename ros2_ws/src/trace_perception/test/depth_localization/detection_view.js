// 서버의 7단계 탐지 레코드를 목록·상세·지도에 필요한 표시 데이터로 변환한다.
// 여기서는 이미지나 DOM을 직접 그리지 않는다. index.html이 결과를 받아 표시한다.
const detectionView = (() => {
  const missing = '확보 전';
  const measurementStates = {success: '측정 완료', partial: '부분 측정', failed: '측정 실패'};
  const stabilityStates = {
    stable: '안정화 완료', warming_up: '샘플 수집 중',
    invalid_measurement: '유효한 측정값 없음', stale_measurement: '이전 측정 시각'
  };
  const reasons = {
    insufficient_samples: '유효 Depth 샘플 부족',
    ambiguous_depth: '깊이 분포 불확실',
    invalid_bbox: '유효하지 않은 BBox',
    depth_measurement_error: 'Depth 측정 오류'
  };

  // 좌표 세 성분이 모두 유한해야 실제 위치로 취급한다. 좌표와 거리는 미터 단위다.
  function finitePoint(point) {
    return Array.isArray(point) && point.length === 3 && point.every(Number.isFinite);
  }

  function coordinates(point) {
    return finitePoint(point) ? '(' + point.map(value => value.toFixed(3)).join(', ') + ') m' : missing;
  }

  function distance(value) {
    return Number.isFinite(value) && value >= 0 ? value.toFixed(3) + ' m' : missing;
  }

  // 물품별 원본·안정화 측정값과 표시 문구를 준비한다. 지도는 유효한 원본 Map 좌표가 있을 때만
  // 표시하며, 안정화가 완료된 유효 Map 좌표가 있으면 마커에는 그 좌표를 우선 사용한다.
  function rows(items) {
    return items.map(({record, overlay}) => {
      const fields = record.candidate_fields;
      const data = record.internal;
      const measurement = data.measurement;
      const raw = measurement.raw;
      const stable = measurement.stabilization;
      const mapReady = measurement.map_position_ready === true && finitePoint(raw.map_xyz_m);
      const stableReady = stable?.status === 'stable' && finitePoint(stable.stable_map_xyz_m);
      const crop = data.crop;
      const cropUrl = crop?.media_type === 'image/png' && typeof crop.data_base64 === 'string'
        && /^[A-Za-z0-9+/]+={0,2}$/.test(crop.data_base64)
        ? 'data:image/png;base64,' + crop.data_base64 : null;
      return {
        index: data.index, objectId: data.object_id, name: data.item_name,
        score: String(fields.score), cropUrl, overlay,
        state: measurementStates[measurement.status] ?? measurement.status,
        reason: reasons[measurement.reason] ?? measurement.reason,
        detail: measurement.detail,
        mapPoint: mapReady ? (stableReady ? stable.stable_map_xyz_m : raw.map_xyz_m) : null,
        raw: [
          ['거리', distance(raw.distance_m)],
          ['Camera' + (data.frames.camera ? ' · ' + data.frames.camera : ''), coordinates(raw.xyz_m)],
          ['Base' + (data.frames.base ? ' · ' + data.frames.base : ''), coordinates(raw.base_xyz_m)],
          ['Map' + (data.frames.map ? ' · ' + data.frames.map : ''), coordinates(raw.map_xyz_m)]
        ],
        stable: stable ? [
          ['거리', distance(stable.stable_distance_m)],
          ['Map', coordinates(stable.stable_map_xyz_m)],
          ['상태', (stabilityStates[stable.status] ?? stable.status) +
            ' · ' + stable.valid_samples + '/' + stable.required_samples + ' 샘플']
        ] : null
      };
    });
  }

  // 물품을 분석한 프레임과 화면에 보이는 프레임이 다르면 상자를 그리지 않는다.
  function overlays(rows, frameId, visibleId) {
    return frameId === visibleId ? rows.filter(row => row.overlay) : [];
  }

  return {rows, overlays};
})();

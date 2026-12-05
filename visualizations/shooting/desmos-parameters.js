// Read from the open Desmos graph on 2026-12-04. No remote graph was modified.
window.DESMOS_SHOT = {
  source: 'https://www.desmos.com/calculator/oyg0slmzjo',
  captured: '2026-12-04',
  radiusMeters: 0.05,
  angleDegrees: 72,
  heightMeters: 0.2,
  rpm: 1890,
  gravity: 9.81,
  transfer: 1,
  variables: {
    radius: 'R_{wheel}', angle: 'a_{shooting}', height: 'h_{initial}',
    rpm: 'v_{rpm}', rps: 'v_{rps}', speed: 'v_{initial}'
  },
  expressions: [
    'v_rps = v_rpm / 60',
    'v_initial = v_rps * 2 * pi * R_wheel',
    'z(d) = h_initial + d*tan(a_shooting) - g*d^2/(2*v_initial^2*cos(a_shooting)^2)'
  ],
  note: 'The angle called a_initial in conversation is a_shooting in this graph. Its evaluated gravity is 9.81; the stored g=9.4 expression is clamped by slider bounds 9.81..9.81.'
};

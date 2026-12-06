(() => {
  'use strict';
  const positions = {
    closest: {
      title: 'Head-on · near the closest position',
      explanation: 'Small position changes can create useful clearance. The top view places the robot 1 inch farther from the hive than the original closest side view; these two near-position diagrams intentionally show different placements.',
    },
    farthest: {
      title: 'Farthest head-on shot facing the hive',
      explanation: 'The shot is centered, but the robot’s rear touches the wall. At this fixed center, the wall leaves no room for left/right rotation; moving forward creates room for aiming corrections.',
    },
    'corner-closest': {
      title: 'Closest corner facing the hive',
      explanation: 'An angled approach changes range, heading and camera pose. The top view contains two separate legal orientation bands. Reposition the robot to avoid turning through the wall-conflict gap.',
    },
    'corner-farthest': {
      title: 'Farthest corner facing the hive',
      explanation: 'A longer diagonal shot changes both required wheel speed and tag pose. The wall limits rotation in one direction; repositioning can create room for aiming corrections.',
    },
  };
  const picker = document.getElementById('position');
  const image = document.getElementById('position-diagram');
  const buttons = [...document.querySelectorAll('[data-view]')];
  let view = 'top';
  function render() {
    const position = positions[picker.value];
    const name = `${view === 'top' ? 'top' : 'trajectory'}-${picker.value}`;
    image.src = `../shooting/${name}.svg`;
    image.setAttribute('height', view === 'top' ? '850' : '740');
    image.alt = view === 'top'
      ? `${position.title}: robot position, left and right trajectory limits, and predicted AprilTag yaw, roll and bearing.`
      : `${position.title}: side-view lower and upper entry trajectories, launch angle, camera-to-AprilTag distance, and field position.`;
    document.getElementById('position-title').textContent = position.title;
    document.getElementById('position-explanation').textContent = position.explanation;
    document.getElementById('view-explanation').textContent = view === 'top'
      ? 'Top-view paths bound full-ball entry through the opening. Solid limits also keep the robot inside the field. The camera table relates those directions to predicted AprilTag yaw, roll and bearing.'
      : 'Lower and upper trajectories bound ideal entry at a fixed launch elevation. The blue line shows camera-to-AprilTag distance. Practical shots need clearance inside these boundaries and a calibrated speed target.';
    const link = document.getElementById('open-position');
    link.href = `../shooting/${name}.html`;
    link.textContent = `Open the full ${view === 'top' ? 'top' : 'side'} view →`;
    buttons.forEach(button => button.setAttribute('aria-pressed', String(button.dataset.view === view)));
  }
  picker.addEventListener('change', render);
  buttons.forEach(button => button.addEventListener('click', () => { view = button.dataset.view; render(); }));
  // Only announce user-driven diagram changes, rather than the initial page load.
  document.getElementById('position-title').setAttribute('aria-live', 'polite');
  render();
})();

// Illustrative coupling around the fitted rest pose. Angles are in degrees.
export const REST_ELBOW = 69.2773646984571;
export const HUMAN_LIMITS = {abduction:[-15,80],forward:[-25,90],elbow:[0,130],wrist:[-50,50]};
export const MOTOR_LIMITS = {shoulder_1:[-80,15],shoulder_2:[-90,25],elbow:[-REST_ELBOW,130-REST_ELBOW],wrist:[-50,50]};
export const armsDownHuman = () => ({abduction:0,forward:0,elbow:0,wrist:0});
export const restHuman = () => ({abduction:0,forward:0,elbow:REST_ELBOW,wrist:0});
export const humanToMotor = h => ({shoulder_1:-h.abduction,shoulder_2:-h.forward,elbow:h.elbow-REST_ELBOW,wrist:h.wrist});
export const motorToHuman = m => ({abduction:-m.shoulder_1,forward:-m.shoulder_2,elbow:REST_ELBOW+m.elbow,wrist:m.wrist});
export const clamp = (value, limits) => Math.min(limits[1], Math.max(limits[0],value));

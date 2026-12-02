\set ON_ERROR_STOP on
BEGIN;
-- Field ramps on 610 EB have Queue + Passage (+ HOV Bypass), no Merge detector.
-- Keep Green: it is the meter's own green-indication count, and IRIS needs a G
-- detector at the r_node to find a meter's entrance node.
-- Retire the simulated Merge detectors (kept, so controller pins stay contiguous).
UPDATE iris.detector SET abandoned = true
 WHERE controller = 'sumo_ctl' AND lane_code = 'M';
-- Add one Passage detector per metered ramp (SUMO detPass1xx -> dP1xx), pins after the last one.
INSERT INTO iris.detector (name, controller, pin, r_node, lane_code, lane_number,
                           abandoned, force_fail, auto_fail, field_length, fake, notes)
SELECT 'dP' || substr(name, 3), controller,
       (SELECT max(pin) FROM iris.detector WHERE controller = 'sumo_ctl') + row_number() OVER (ORDER BY name),
       r_node, 'P', 1, false, false, false, field_length, fake, notes
  FROM iris.detector WHERE controller = 'sumo_ctl' AND lane_code = 'M';
-- dEx114A-D are EB10 mainline lanes just past the University merge, labeled as
-- exits. The field has no detectors there, and as exits they removed J117's
-- mainline flow twice (here and at EB10a). Retire them.
UPDATE iris.detector SET abandoned = true
 WHERE controller = 'sumo_ctl' AND name IN ('dEx114A', 'dEx114B', 'dEx114C', 'dEx114D');
COMMIT;

\set ON_ERROR_STOP on
BEGIN;
DELETE FROM iris.detector WHERE controller = 'sumo_ctl' AND lane_code = 'P' AND name LIKE 'dP1%';
UPDATE iris.detector SET abandoned = false WHERE controller = 'sumo_ctl' AND lane_code IN ('M', 'G');
UPDATE iris.detector SET abandoned = false WHERE controller = 'sumo_ctl' AND name IN ('dEx114A', 'dEx114B', 'dEx114C', 'dEx114D');
COMMIT;

\set ON_ERROR_STOP on
BEGIN;
-- Test network (610EB) r_nodes, made consistent with the SUMO network.
-- Every SUMO junction had been imported as an r_node. Keep only mainline
-- points, metered entrances, stations and exits.

-- 1. Exits: exit detectors (X) go on EXIT r_nodes, as in the field.
UPDATE iris.r_node SET node_type = 2, station_id = NULL, lanes = 1
 WHERE name ~ '^n-dEx1(0[1-9]|1[0-3])$';

-- 2. Deactivate r_nodes that are not on the mainline: ramp origins (duplicate
--    entrances 200 m upstream of each meter), ramp-internal and exit-ramp junctions.
UPDATE iris.r_node SET active = false WHERE name IN ('n-J101', 'n-J105', 'n-J11', 'n-J115', 'n-J116', 'n-J133', 'n-J150', 'n-J151', 'n-J152', 'n-J153', 'n-J154', 'n-J155', 'n-J156', 'n-J157', 'n-J158', 'n-J159', 'n-J160', 'n-J161', 'n-J162', 'n-J163', 'n-J164', 'n-J165', 'n-J166', 'n-J167', 'n-J168', 'n-J169', 'n-J170', 'n-J171', 'n-J172', 'n-J173', 'n-J174', 'n-J176', 'n-J177', 'n-J178', 'n-J179', 'n-J180', 'n-J181', 'n-J182', 'n-J199', 'n-J20', 'n-J200', 'n-J201', 'n-J202', 'n-J203', 'n-J204', 'n-J205', 'n-J206', 'n-J207', 'n-J208', 'n-J36', 'n-J44', 'n-J49', 'n-J64', 'n-J73', 'n-J84', 'n-J93');

-- 3. Mainline junctions mark lane changes: lanes = lanes of the SUMO mainline edge leaving them.
UPDATE iris.r_node SET lanes = 2 WHERE name = 'n-J10';  -- was 3
UPDATE iris.r_node SET lanes = 2 WHERE name = 'n-J111';  -- was 3
UPDATE iris.r_node SET lanes = 2 WHERE name = 'n-J13';  -- was 3
UPDATE iris.r_node SET lanes = 2 WHERE name = 'n-J22';  -- was 3
UPDATE iris.r_node SET lanes = 2 WHERE name = 'n-J30';  -- was 3
UPDATE iris.r_node SET lanes = 2 WHERE name = 'n-J34';  -- was 3
UPDATE iris.r_node SET lanes = 2 WHERE name = 'n-J50';  -- was 3
UPDATE iris.r_node SET lanes = 2 WHERE name = 'n-J62';  -- was 3
UPDATE iris.r_node SET lanes = 2 WHERE name = 'n-J68';  -- was 3
UPDATE iris.r_node SET lanes = 2 WHERE name = 'n-J79';  -- was 3
UPDATE iris.r_node SET lanes = 2 WHERE name = 'n-J92';  -- was 3
UPDATE iris.r_node SET lanes = 3 WHERE name = 'n-J99';  -- was 4
COMMIT;

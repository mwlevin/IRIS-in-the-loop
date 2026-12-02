\set ON_ERROR_STOP on
-- Restore r_node type/lanes/active/station from r_node_backup.csv (run from the folder holding it).
BEGIN;
CREATE TEMP TABLE r_node_bak (name text, node_type int, lanes int, active boolean, station_id text);
\copy r_node_bak from 'r_node_backup.csv' csv header
UPDATE iris.r_node r SET node_type = b.node_type, lanes = b.lanes, active = b.active, station_id = b.station_id
  FROM r_node_bak b WHERE r.name = b.name;
COMMIT;

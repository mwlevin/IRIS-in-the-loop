# IRIS database changes for the 610EB SUMO test network

Apply in this order to the local `tms` database (`psql -h localhost -U tms tms -f <file>`):

1. `sim_match_field.sql`: match the field detectors. Retire the simulated Merge (M)
   detectors (field ramps have Queue + Passage), add one Passage (P) detector per
   metered ramp (dP102–dP111), and retire dEx114A–D (EB10 mainline lanes that were
   labeled as exits; the field has no detectors there). Green (G) detectors stay:
   IRIS finds a meter's entrance r_node through them.
2. `fix_test_network.sql`: make the r_nodes match the SUMO network. Exits become EXIT
   r_nodes (as in the field); r_nodes that are not on the mainline (ramp origins,
   ramp-internal and exit-ramp junctions, imported from every SUMO junction) are
   deactivated; mainline junctions get the lane count of the SUMO edge leaving them,
   so the CTM splits links where lanes change.

Each has a `_REVERT.sql`. `fix_test_network_REVERT.sql` restores from
`r_node_backup.csv` (the r_nodes before step 2); run it from this folder.

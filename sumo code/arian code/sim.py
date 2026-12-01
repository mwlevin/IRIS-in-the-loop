from mpro import *
import random
import os

class Simulation:
    def __init__(self, network: str, demand: str, output: str, seed: int = None) -> None:
        self.network = sumolib.net.readNet(network)
        self.links = self.network.getEdges()
        self.demand = demand
        self.output = output
        self.seed = seed if seed is not None else random.randint(0, 9999)

        self.rampnodes = []
        self.Es, self.Er, self.Eh, self.Er_merge = set(), set(), set(), set()
        self.prepare_simulation()

        self.commands = [
            "sumo", 
            "-n", network, 
            "-r", demand, 
            "--time-to-teleport", "-1", 
            "--step-length", "0.05", 
            "--tripinfo-output", self._get_seeded_output(),
            "--seed", str(self.seed),
            "--random"
        ]

    def _get_seeded_output(self):
        # Modify output filename to include seed information
        base, ext = os.path.splitext(self.output)
        return f"{base}_seed{self.seed}{ext}"

    def prepare_simulation(self):
        for link in self.links:
            linkstr = link.getID()

            if "ramp" in linkstr and "start" in linkstr.lower():
                self.Er.add(link)
                self.rampnodes.append(link.getToNode())
            elif "ramp" in linkstr and "end" in linkstr.lower():
                self.Er_merge.add(link)
            else:
                self.Eh.add(link)
        
        self.E_entry = self.Er.union({self.network.getEdge("entry")})

    def run(self, T: int = 7200) -> None:
        print(f"Starting simulation with seed {self.seed}")
        traci.start(self.commands)

        t = 0
        CYCLE = 30
        MPRO_REFRESH = 30

        green_number = {r.getID(): 0 for r in self.rampnodes}
        green_number[self.rampnodes[0].getID()] = 1
        red_number = {r.getID(): 0 for r in self.rampnodes}
        rampnode_redTimes={r.getID(): 0 for r in self.rampnodes}

        while t < 7200:

            
            if t % MPRO_REFRESH == 0:
                for rampnode in self.rampnodes:
                    r = rampnode.getID()
                    rampnode_redTimes[r]=0
                    ramp_rate = optimal_control(rampnode)
                    
                    green_times_per_cycle = int(np.ceil(ramp_rate * CYCLE/3))
                    red_duration_per_cycle = round((CYCLE - green_times_per_cycle * 3) / max(green_times_per_cycle, 1),1)
                    rampnode_redTimes[r] = red_duration_per_cycle

            for rampnode in self.rampnodes:
                r = rampnode.getID()
                if green_number[r] == 3:
                    if red_number[r] < rampnode_redTimes[r]:
                        traci.trafficlight.setPhase(r, 1)
                        red_number[r] = round(red_number[r] + 0.1, 1) 
                    if red_number[r] == rampnode_redTimes[r]:
                        green_number[r] = 0
                        red_number[r] = 0
                else:
                    traci.trafficlight.setPhase(r, 0)
                    green_number[r] = round(green_number[r] + 0.1, 1)
                print(f"t={t:.1f}, rampnode={r}, green_number={green_number[r]}, red_number={red_number[r]}, red_duration_per_cycle={rampnode_redTimes[r]}")        
            t = round(t + 0.1, 1)
            traci.simulationStep(t)

        traci.close()

if __name__ == "__main__":
    net = "site_trial.net.xml"
    # demand = ["MD_equal_demand.rou.xml","MD_fullACC.rou.xml","MD_fullAV.rou.xml","MD_fullHV.rou.xml","MD_highAV.rou.xml",
    #           "HD_equal_demand.rou.xml","HD_fullACC.rou.xml","HD_fullAV.rou.xml","HD_fullHV.rou.xml","HD_highAV.rou.xml"]
    # output = ["MP_MD_equal_demand_tripinfooutput.xml","MP_MD_fullACC_tripinfooutput.xml","MP_MD_fullAV_tripinfooutput.xml","MP_MD_fullHV_tripinfooutput.xml","MP_MD_highAV_tripinfooutput.xml",
    #           "MP_HD_equal_demand_tripinfooutput.xml","MP_HD_fullACC_tripinfooutput.xml","MP_HD_fullAV_tripinfooutput.xml","MP_HD_fullHV_tripinfooutput.xml","MP_HD_highAV_tripinfooutput.xml"]
    # demand = ["FullHV.rou.xml"]
    # output = ["trial_twolane_MP_FullHV169SN.xml"]


    demand = ["MD_fullHV.rou.xml","MD_fullHV.rou.xml","HD_fullHV.rou.xml","HD_fullHV.rou.xml"]
    output = ["MP_regularFD_MD_fullAV_tripinfooutput.xml","MP_regularFD_MD_highAV_tripinfooutput.xml","MP_regularFD_HD_fullAV_tripinfooutput.xml","MP_regularFD_HD_highAV_tripinfooutput.xml"]
  
    
    # Define seeds to test
    seeds = range(10)
    # seeds = range(1)

    for seed in seeds:
        for i in range(len(demand)):
           
            seed_output_dir = f"seed_{seed}_results"
            os.makedirs(seed_output_dir, exist_ok=True)
            
            seeded_output = os.path.join(seed_output_dir, output[i])
            
            sim = Simulation(net, demand[i], seeded_output, seed)
            sim.run()
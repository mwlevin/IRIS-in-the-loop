# Initialization copied from SUMO documentation
from __future__ import absolute_import
from __future__ import print_function
import os
import sys
import optparse
import time
from mpro import *
import socket





'''
if 'SUMO_HOME' in os.environ:
    tools = os.path.join(os.environ['SUMO_HOME'], 'toocls')
    sys.path.append(tools)
else:
    sys.exit("please declare environment variable 'SUMO_HOME'")
    
'''


from sumolib import checkBinary
import traci
import threading

# debugging: write vehicle positions every period to <directory>_veh_positions.csv
DUMP_POSITIONS = True

def get_options():
    optParser = optparse.OptionParser()
    optParser.add_option("--nogui", action="store_true",default=False, help="run the commandline version of sumo")
    options, args = optParser.parse_args()
    return options


# Import Functions used
from densityFunctions_3 import computeRed, computeSwitchMeter,calcRateLimits, computeRedFlush, computeSwitchFlush, computeSwitchMeterStopped

# Define function to run script
# Control: 1 (meter on) 2 (meter off)
# critDensity and jamDensity: Critical and Jam Densities used in algorithm
# rampStorageLength: Length of ramp that can be used for queue storage (upstream of meter, depends on site)

def run(networkname, directory, control,critDensity,jamDensity,rampStorageLength,alpha_desired,alpha_low):
    
    network = sumolib.net.readNet(networkname)
    links = network.getEdges()

    '''
    rampnodes = dict()
    Es, Er, Eh, Er_merge = set(), set(), set(), set()
    
    
    for link in links:
        linkstr = link.getID()

        if "ramp" in linkstr and "start" in linkstr.lower():
            Er.add(link)
            rampnodes[link.getToNode().getID()] = link.getToNode()
        elif "ramp" in linkstr and "end" in linkstr.lower():
            Er_merge.add(link)
        else:
            Eh.add(link)
    
    E_entry = Er.union({network.getEdge("entry")})
    '''
        
        
    if control:
        print("meter active")
    else:
        print("meter disabled")
        
        
    # Define Constants and Initialization
    steps_per_sec = 20
    stepsize = 1/steps_per_sec
    step = 0
    time_period = 30
    
    avg_rate = 0
    count_rate = 0
    
    test = False
    
    min_red_time = 1 # constant minimum red time for meter
    green_time = 3 # constant green time for meter
    
    phase = 'notStarted' # Initial Phase
    phase1 = 'notStarted' # Initial Phase
    phase2 = 'notStarted' # Initial Phase
    
    
    total_expected = 0
    total_actual = 0
    total_green = 0
    
    
    meters = []
    lanes = dict()
    
    with open(directory+"/meters.txt") as file:
        lines = [line.rstrip() for line in file]
        for line in lines:
            data = line.split()
            meters.append(data[0])
            lanes[data[0]] = data[1]
    
    #lanes["J3"] = "rampStart_0"
    #lanes["J9"] = "ramp2Start_0"
    
    print("meters: ", meters)
    print("lanes: ", lanes)
    
    
    # detPass1 and detPass3 hvae the same location as detPass2 and detPass 4 but a different period?
    detectors = []
    with open(directory+"/detectors.txt") as file:
        detectors = [line.rstrip() for line in file]
    
    print("detectors: ", detectors)
    
    #detectors = ["detDemandA", "detDemandB", "detDemandC", "detDemandD", "detMerge1", "detMerge2", "detGreen1", "detGreen2", "detDown1", "detDown2", "detPass2", "detPass4", "detUp1", "detUp2", "detDSA1", "detDSA2", "detDSB1", "detDSB2", "detUSB1", "detUSB2"]
    
    connection = None
    
    if DUMP_POSITIONS:
        posfile = open(directory+"_veh_positions.csv", "w")
        posfile.write("sim_time,wall_time,veh,edge,lane,pos,speed\n")
    
    if control and not test:
        
        host = "localhost"
        port = 5452
    
        print("connecting to IRIS server ", host, port);
        
        while(True):
            try:
                connection = socket.socket()
                connection.connect((host, port))
                break
            except ConnectionRefusedError:
                print("Waiting for IRIS server")
                time.sleep(1)
                
        print("connected")
    else:
        print("test only, no server conection")
    
    
    
    endStep = 3600* steps_per_sec *1.0 # Time to simulate (0.05 seconds steps)

    print("all lanes")
    for i in traci.lane.getIDList():
        print("\t", i)
    
    
    cc = {d : 0 for d in detectors}
    passed = {d : 0 for d in detectors}
    
    detectors_abbrv = dict()
    vehIds = dict()
    #counts = dict()
    #occupancies = dict()
    
    for det in detectors:
        vehIds[det] = set()
        #counts[det] = 0
        #occupancies[det] = 0
        # necessary due to limitations of PSQL database
        detectors_abbrv[det] = det.replace("Demand", "D").replace("Exit", "Ex").replace("Down", "Do").replace("Pass", "P").replace("Green", "G").replace("Merge", "M").replace("det", "d")
        
    
    metering_rates = dict()
    
    for m in meters:
        metering_rates[m] = dict()
        metering_rates[m]["on"] = False
        metering_rates[m]["last-green"] = 0
        metering_rates[m]["rate"] = -1
        metering_rates[m]["lane"] = 0
        metering_rates[m]["green-count"] = 0
        
        traci.lane.setDisallowed(lanes[m], ['passenger'])
        
    listen_thread = None
        
    
         
    speeds = dict()
    waitingTime = dict()
    dataCount = 0
    
    for id in traci.lane.getIDList():
        speeds[id] = 0
        waitingTime[id] = 0
            
    # START SIMULATION, RUN FOR SET TIME
    while step <= endStep:
        
        
        
        current_ms = time.time() * 1000
        
        print("\nSUMO time ", step*stepsize, "sec / ", endStep*stepsize, "sec\n")
        
        
        
        
        
        # get detector data
        if step > 0:
            
            # testing occupancy
            if "610EB" in directory:
                upstream_occ = traci.lane.getLastStepVehicleNumber('EB610-17_0') + traci.lane.getLastStepVehicleNumber('EB610-17_1')
                downstream_occ = traci.lane.getLastStepVehicleNumber('EB610-18_0') + traci.lane.getLastStepVehicleNumber('EB610-18_1') + traci.lane.getLastStepVehicleNumber('EB610-18_2')
                ramp_occ = traci.lane.getLastStepVehicleNumber('rmp-EB610/NBNoble_0') + traci.lane.getLastStepVehicleNumber('rmp-EB610/NBNoble_1')
                
                print(step*stepsize, "J89 occ check", upstream_occ, downstream_occ, ramp_occ)
            elif "test_network" in directory:
                upstream_occ = traci.lane.getLastStepVehicleNumber('switchACC_0') + traci.lane.getLastStepVehicleNumber('switchACC_1')
                downstream_occ = traci.lane.getLastStepVehicleNumber('endSeg_0') + traci.lane.getLastStepVehicleNumber('endSeg_1')
                ramp_occ = traci.lane.getLastStepVehicleNumber('ramp2End_0') #+ traci.lane.getLastStepVehicleNumber('ramp2End_1')
                ramp_queue = traci.lane.getLastStepVehicleNumber('ramp2Start_0')+traci.lane.getLastStepVehicleNumber('ramp2Start_1')
                
                print(step*stepsize, "J9 occ check", upstream_occ, downstream_occ, ramp_occ)
                print("\t", "ramp queue", ramp_queue)
            
            
            for det in detectors:
                
                # update detector counts
                detcount = readCount(det, vehIds[det])
                
                passed[det] = detcount
                cc[det] += detcount
                #counts[det] += count
                det_occ = traci.inductionloop.getLastIntervalOccupancy(det)
                
                q = detcount / (30.0/3600) #veh/hr
                u = traci.inductionloop.getLastIntervalMeanSpeed(det) * 2.23694 # m/s -> mi/hr
                
                k = 0
                if u > 0:
                    k = q/u
                elif det_occ > 0.01:
                    k = 191 # jam d
                    
                
                    
                
                
                k = k  # testing
                
                
                #occ = det_occ * 30.0/100  # 0.5 for testing # this is a percentage of the time step, so multiply by period (30sec) to get time
                #occupancies[det] += occ
                
                
                print("detector ", det, "count=", detcount, "cc=", cc[det], "occupancy=", det_occ, "as % of 30sec interval")
                    
                # passing k directly because it's easier
                msg = "det,"+detectors_abbrv[det]+","+str(detcount)+","+str(k)
                #counts[det] = 0
                #occupancies[det] = 0
                
                if control and not test:
                    sendMessage(connection, msg)
            
            # debugging: record every vehicle's position at the end of this period,
            # to compare against the IRIS CTM state estimate
            if DUMP_POSITIONS:
                wall = time.time()
                for vid in traci.vehicle.getIDList():
                    posfile.write("%.1f,%.3f,%s,%s,%d,%.2f,%.2f\n" % (step*stepsize, wall, vid,
                        traci.vehicle.getRoadID(vid), traci.vehicle.getLaneIndex(vid),
                        traci.vehicle.getLanePosition(vid), traci.vehicle.getSpeed(vid)))
                posfile.flush()
        
        
        for meter in meters:
            passCount = dict()
            laneUse = dict()
            queueCount = 0
            
            mergelane = ""
            queuelane = ""
            ramp = ""
            
            if "test_network" in directory:
                ramp = lanes[meter].replace("_0", "")
                mergelane = ramp.replace("Start", "End")
                queuelane = ramp
            elif "610" in directory:
                ramp = lanes[meter].replace("_0", "")
                queuelane = ramp
                mergelane = ramp.replace("rmp", "merge")
            
            
            for det in detectors:
                detlane = traci.inductionloop.getLaneID(det)
                if "G" in det and (detlane == mergelane+"_0" or detlane == mergelane+"_1"):
                    passCount[detlane] = passed[det]
            
            laneUse[queuelane+"_0"] = traci.lane.getLastStepVehicleNumber(queuelane+"_0")
            laneUse[queuelane+"_1"] = traci.lane.getLastStepVehicleNumber(queuelane+"_1")
            
            rate = metering_rates[meter]["rate"]
            
            if rate > 0:
                
                green_step = metering_rates[meter]["green-count"]
                total_green += green_step
                metering_rates[meter]["green-count"] = 0
                
                for link in passCount:
                    total_actual += passCount[link]
                
                for link in laneUse:
                    total_expected += rate * 30.0/3600 / 2
                    
                print("compare rate", meter, "expected is ", rate * 30.0/3600, "actual is ", passCount, "lane use is ", laneUse, "green is ", green_step)
                    #"ds lane use is ", traci.lane.getLastStepVehicleNumber(mergelane+"_0"), traci.lane.getLastStepVehicleNumber(mergelane+"_1"))
        
        if control:
            if test:
                for meter in meters:
                    rate = 1200
                    

                    updateRate(meter, rate, metering_rates)
            else:
                # wait for meter rates
                for i in range(0, len(meters)):
                    meter = ""
                    rate = -1
            
                    message = readLine(connection)
                    meter, rate = processMessage(message)
                    
                    
                    mine = rate
                    '''
                    arian = optimal_control(rampnodes[meter])
                    
                    if arian >= 0 :
                        arian = max(300, arian * 2107)
                        
                    
                    
                    print("compare rates", mine, arian)
                    '''
                    
                    updateRate(meter, mine, metering_rates)
                  
      
        sim_start_ms = time.time()* 1000
        
        # progress sim by time_period (probably 30sec)
        for i in range(0, round(time_period/stepsize)):
            
            dataCount += 1
            for id in traci.lane.getIDList():
                speeds[id] += traci.lane.getLastStepMeanSpeed(id)
                waitingTime[id] += traci.lane.getWaitingTime(id)

            # meter timing
            for m in meters:

                if rate == 0:
                    traci.lane.setDisallowed(lanes[m], []) # Now 2 lines form for meter
                    traci.trafficlight.setPhase(m, 1)
                    continue
                    
                rate = metering_rates[m]["rate"]
                headway = 3600.0/rate * steps_per_sec
                
                
                
                # set traffic signal
                if rate < 0:
                    traci.trafficlight.setPhase(m, 0)
                    #traci.lane.setDisallowed(lanes[m], ['passenger']) # disable lane 1
                    traci.trafficlight.setPhase(m, 0) # this is set to gg phase
                else:
                    actual_green_time = green_time
                    
                    avg_rate += rate
                    count_rate += 1
                    
                    if rate >= 1200:
                        actual_green_time = 3.5
                        
                    traci.lane.setDisallowed(lanes[m], []) # Now 2 lines form for meter
                    
                    #print("check rate", rate)
                    if(rate <= 1900):
                        # switch to rr
                        if step - metering_rates[m]["last-green"] == actual_green_time * steps_per_sec:
                            traci.trafficlight.setPhase(m, 1)
                            metering_rates[m]["lane"] = 1 - metering_rates[m]["lane"] # switch active lane
                            
                            
                            #print("check green count", m, metering_rates[m]["green-count"])
                            
                            #print(m, "transition red", step, metering_rates[m]["last-green"])
                            #print("\tphase check ", m, traci.trafficlight.getPhase(m))
                        elif step - metering_rates[m]["last-green"] >= headway:
                            
                            
                            
                            if metering_rates[m]["lane"] == 0:
                                traci.trafficlight.setPhase(m, 2) # rg
                                metering_rates[m]["green-count"] += 1
                            else:
                                traci.trafficlight.setPhase(m, 3) # gr
                                metering_rates[m]["green-count"] += 1
                        
                            #print(m, "transition green", metering_rates[m]["lane"], step, metering_rates[m]["last-green"], headway, "phase", traci.trafficlight.getRedYellowGreenState(m), )
                            
                            metering_rates[m]["last-green"] = step
                    
                            
                         
                
            traci.simulationStep() # Progress Sim by 1 time step
            step += 1
            
        # end if no vehicles remaining
        if traci.simulation.getMinExpectedNumber() == 0:
            break
            
        used_ms = time.time() * 1000 - sim_start_ms
        
        print("simulation cpu time ", used_ms/1000.0)
                    
            
    for id in traci.lane.getIDList():
        speeds[id] = speeds[id] / dataCount
        waitingTime[id] = waitingTime[id] / dataCount
        
    if count_rate > 0:
        avg_rate = avg_rate / count_rate
    else:
        avg_rate = 0
    
    print("total expected", total_expected, "actual", total_actual, "green", total_green)
    print("avg metering rate", avg_rate)
    
    with open("total expected.txt", "w") as f:
        f.write("total expected\t"+str(total_expected)+"\tactual\t"+str(total_actual)+"\tgreen\t"+str(total_green)+"\n")
        f.write("avg metering rate\t"+str(avg_rate)+"\n")
    
    with open("output.txt", "w") as f:
        for lid in traci.lane.getIDList():
            if 'ent' not in lid and 'rmp' not in lid and '/' not in lid:
                f.write(str(lid)+ "\t"+ str(speeds[lid])+ "\n")
        f.write("\n")
        
        for lid in traci.lane.getIDList():
            if 'rmp' in lid or "ramp" in lid:
                ent_name = "ent-"+lid[4:0]
                incCount = 0
                
                for det in detectors:
                    if ent_name+"_0" == traci.inductionloop.getLaneID(det) or ent_name+"_1" == traci.inductionloop.getLaneID(det):
                        incCount += cc[det]
                    
                f.write(str(lid)+ "\t"+ str(waitingTime[lid])+ "\t"+str(incCount) + "\n")
                      
 
    traci.close()
    sys.stdout.flush()
    
    

    
    if control and not test:
            
        connection.shutdown(0)
    
    #return(passage1_count,demand1_count,meter1Activate,flush1Activate,stopped1Activate,min1Rates,max1Rates,rates1,passage2_count,demand2_count,meter2Activate,flush2Activate,stopped2Activate,min2Rates,max2Rates,rates2)
    
def sendMessage(connection, msg):
    #print("sending \""+msg+"\"")
    connection.sendall((msg+"\n").encode())

def readCount(detector, vehIds):
    new_vehIds = traci.inductionloop.getLastIntervalVehicleIDs(detector)
    
    oldcount = len(vehIds)
    for id in new_vehIds:
        vehIds.add(id)
    
    newcount = len(vehIds)
    
    return newcount - oldcount
    

def readLine(sock):
    data = ""
    while True:
        chunk = sock.recv(1)
        if not chunk:
            break  # Connection closed or error
        
        #print(str(chunk), data)
        if chunk == b'\n':
            return data  # Return the line without the newline character
        else:
            data += str(chunk)[2]
    return data # Return any remaining data, even if it's not a complete line


def updateRate(meter, rate, metering_rates):
    if rate != metering_rates[meter]["rate"]:
        metering_rates[meter]["rate"] = rate
        metering_rates[meter]["changed"] = True
        
        print("rate changed", meter, metering_rates[meter]["rate"], metering_rates[meter]["changed"])
        
        

def listen(metering_rates):
    while True:
        message = readLine(connection)
        if message == "":
            continue
        
        meter, rate = processMessage(message)
        updateRate(meter, rate, metering_rates)
           
def processMessage(message):
    print("received \""+message+"\"")
    
    
    
    s = message.split(",")
    
    if s[0] == "meter-rate":
        meter = s[1][s[1].index("-")+1:]
        rate = s[2]
        if rate == "null":
            rate = -1 # change this, I'm not sure what "null" rate is
        else:
            rate = int(rate)
            
        return meter, rate
        



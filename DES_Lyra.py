import numpy as np
from Components import LoadPort, LoadLock, Arm, ProcessChamber, BufferBox
import networkx as nx
import matplotlib.pyplot as plt
from LYRA_GRAPH import LYRA
from collections import defaultdict, deque
from parser import Parser, Event, WaferRoute, WaferState, RouteStep
import heapq as hq
import logging 


class DES:
    def __init__(self, system : LYRA, parser : Parser):
        self.system = system.system_graph
        self.nodes_states = system.node_states

        self.event_queue = []
        self.transfer_request_queue = deque()  
        # we need to track when all arms are busy and chambers as well
        self.arm_busy_until = {}
        self.chamber_busy_until = {}

        self.current_time = 0

        self.arm_busy_until = {'EFEM_ARM_A':0, 'EFEM_ARM_B':0, 
                               'VAC_ROBOT1_ARM_A':0, 'VAC_ROBOT1_ARM_B':0,
                               'VAC_ROBOT2_ARM_A':0, 'VAC_ROBOT2_ARM_B':0}

        self.completed_wafers = []
        self.loadport_to_degas = {
            'LP1': 'Degas1',
            'LP2': 'Degas2',
            'LP3': 'Degas1',
            'LP4' : 'Degas2'
            }
        
        self.already_reserved = []

        # have our quues for every robot 
        self.EFEM_ROBOT_QUEUE_ARM_A = deque()
        self.EFEM_ROBOT_QUEUE_ARM_B = deque()
        self.VACROBOT1_ARM_A = deque()
        self.VACROBOT1_ARM_B = deque()
        self.VACROBOT2_ARM_A = deque()
        self.VACROBOT2_ARM_B = deque()

        self.wafer_recipe = parser.wafer_recipe
        self.wafer_states = self.initalize_wafer_queue()

        self.hash = {'LP':'LP1', 
                'LL':'LLA',
                'DEGAS':'Degas1',
                'CLEAN':'Clean1',
                'TI':'TI_CH1',
                'NI':'NI_CH1',
                'CU':'CU_CH1',
                'BufferZone_Input':'BUFFER_INPUT',
                'BufferZone_Output':'BUFFER_OUTPUT'}

        # this dictionary will be how we keep track of all times
        # This is where we will adjust this  
        self.PVD = ['CU_CH1', 'CU_CH2']        
        
        self.times = {'transport':7,
                      'LL':40,
                      'LLA':40,
                      'LLB':40,
                      'DEGAS':1500,
                      'Degas1':1500,
                      'Degas2':1500,
                      'BufferZone_Input':5,
                      'BufferZone_Output':5,
                      'BUFFER_INPUT':5,
                      'BUFFER_OUTPUT':5,
                      'LP':0,
                      'LP1':0,
                      'LP2':0,
                      'LP3':0,
                      'LP4':0,
                      'NI':120,
                      'NI_CH1':120,
                      'NI_CH2':120}

    def initalize_wafer_queue(self):
        '''
            This function will be used to determine how to start the wafer ready queue
            Should use the parser that we get 
        
        '''
        wafer_states = {}
        for wafer_id, route in self.wafer_recipe.items():
            wafer_loc = wafer_id.split('_')[0]
            wafer_states[wafer_id] = WaferState(
                wafer_id=wafer_id,
                route=route,
                location=wafer_loc,
                next_step_idx=0,
                arrival_time=0,
                start_time=0, 
                finish_time=0
                )
            
        # we also wake up the dispatcher 
        initial_event = Event(
            time = 0,
            priority= 3,
            event_type="DISPATCH_WAKE",
            payload = {}
        )

        hq.heappush(self.event_queue, initial_event)
            
        return wafer_states

    
    def schedule_event(self, time, priority, event_type, payload):
        """Create and push an Event onto the heap."""
        ev = Event(time=time, priority=priority, event_type=event_type, payload=payload)
        hq.heappush(self.event_queue, ev)
        return ev

    def handle_event(self, event):
        if event.event_type == 'DISPATCH_WAKE':
            # we just imeediately call the dispatcher
            self.dispatcher()

        elif event.event_type == 'ROBOT_MOVE_COMPLETE':
            self.on_robot_move_complete(event.payload)

        elif event.event_type == 'PROCESS_COMPLETE':
            self.on_process_complete(event.payload)

        elif event.event_type == 'FIND_BOTTLENECK':
            self.get_wafers_out(event.payload)

        

    def get_wafers_out(self, payload):
        # first place to start 
        location_to_check = payload['chamber']

        # then we immidately schedule the transfer into a load lock 
        # we should be able to just call dispatcher 
        self.dispatcher(bottle_neck_flag=True, bottle_neck_counter=0, bottleneck_src=location_to_check)

    def on_process_complete(self, payload):
        chamber = payload['chamber']
        state = self.nodes_states[chamber]

        print(f"{self.current_time}|PROCESS_COMPLETE|{None}|{None}|{None}|{None}|{chamber}|{None}|{self.nodes_states[chamber]['slot_availability']}")

        # Mark wafers ready for transport, but KEEP THEM INSIDE
        for i, wafer_id in enumerate(state['slot_availability']):
            if wafer_id is not None:
                self.wafer_states[wafer_id].next_step_idx += 1
                self.wafer_states[wafer_id].transport_status = 1

        # Chamber is not IDLE — it is DONE but still OCCUPIED
        state['condition'] = 'IDLE'

        # also mark the usage to increment by 1 
        state['usage'] += 1 

        # Wake dispatcher to plan removal
        self.schedule_dispatch_wake(self.current_time + 1)


    def on_robot_move_complete(self, payload):
        wafer_id = payload['wafer_id']
        
        chamber = payload['dst']
        slot_idx = payload['reserved_index']
        arm = payload["arm"]
       
       # adding the arm busy until feature here to ensure there is no simaltaneous movement 
        self.arm_busy_until[arm] = self.current_time
        
        prev_chamber_state = self.nodes_states[self.wafer_states[wafer_id].location]
        chamber_state = self.nodes_states[chamber]

        # ------------------------------
        # 1. Move wafer into the chamber
        # ------------------------------
        chamber_state['slot_availability'][slot_idx] = wafer_id

        # Remove reservation entry in reserved_slots
        if 'reserved_slots' in chamber_state:
            if chamber_state['reserved_slots'][slot_idx] == wafer_id:
                chamber_state['reserved_slots'][slot_idx] = None

        # Remove from reserved_by (reservation demand queue)
        if 'reserved_by' in chamber_state and wafer_id in chamber_state['reserved_by']:
            chamber_state['reserved_by'].remove(wafer_id)

        # Remove wafer from previous chamber slot_availability
        if prev_chamber_state['slot_availability']:
            for i, w in enumerate(prev_chamber_state['slot_availability']):
                if w == wafer_id:
                    prev_chamber_state['slot_availability'][i] = None
                    break

        # Remove from reserved_by if present
        if 'reserved_by' in prev_chamber_state and wafer_id in prev_chamber_state['reserved_by']:
            prev_chamber_state['reserved_by'].remove(wafer_id)

        # Optionally, set condition back to IDLE if no wafers remain
        if all(s is None for s in prev_chamber_state['slot_availability']):
            prev_chamber_state['condition'] = 'IDLE'

        # Update wafer's physical state
        self.wafer_states[wafer_id].location = chamber
        self.wafer_states[wafer_id].next_step_idx += 1
        self.wafer_states[wafer_id].transport_status = 0

        print(f"{self.current_time}|WAFER_ARRIVED|{wafer_id}|{prev_chamber_state['obj'].name}|{chamber}|{arm}|{None}|{slot_idx}|{None}")

        # we need to only send the 
        self.schedule_event(time=self.current_time, priority=3, event_type="DISPATCH_WAKE", payload={})

        ch_type = chamber_state['type']

        if ch_type == 'LP':
            self.completed_wafers.append(wafer_id)

        # Multi-wafer chambers (LL, DEGAS, BUFFER):
        # ADDING NEW CONDITION FOR THE SLOT CASE 
        # ['LL', 'DEGAS', 'BUFFER_INPUT', 'BUFFER_OUTPUT', 'LP']
        if ch_type in ['DEGAS']:
            full = all(slot is not None for slot in chamber_state['slot_availability'])

            if not full:
                can_start = False
            else:
                degas_rules = {
                    "LP1": "Degas1",
                    "LP2": "Degas2",
                    "LP3": "Degas1",
                    "LP4": "Degas2"
                    }

                # Determine which Degas chamber we are checking
                chamber_name = chamber  # if you have chamber variable in scope
                                        # otherwise replace with your actual chamber key

                # Extract all wafer IDs in this Degas chamber
                wafers = [slot for slot in chamber_state['slot_availability'] if slot is not None]

                # For each wafer, get its LP prefix (e.g., "LP1")
                wafer_lps = [w.split('_')[0] for w in wafers]

                # Every wafer must be assigned to THIS Degas
                all_correct = all(degas_rules[lp] == chamber_name for lp in wafer_lps)

                can_start = all_correct

        elif ch_type in ['LL', 'BufferZone_Input', 'BufferZone_Output', 'BUFFER_INPUT', 'BUFFER_OUTPUT', 'BUFFER_BOX']:
            wafers_to_check = []
            for wafer_id,_ in self.wafer_states.items():
                if wafer_id not in self.completed_wafers:
                    wafers_to_check.append(wafer_id)

            physical_full = all(slot is not None for slot in chamber_state['slot_availability'])
            wafers_waiting = any(
                self.wafer_states[w_id].grab_current_step().dst == ch_type
                and self.wafer_states[w_id].location != chamber
                for w_id in wafers_to_check)
            can_start = physical_full or not wafers_waiting
        else:
            # Single wafer chambers (PVD, CLEAN, etc.)
            can_start = True


        # Only start if chamber is idle AND ready
        if chamber_state['condition'] == 'IDLE' and can_start:
            process_time = self.times.get(chamber_state['type'], 60)
            finish_time = self.current_time + process_time

            # Mark chamber as BUSY
            chamber_state['condition'] = 'BUSY'
            self.chamber_busy_until[chamber] = finish_time

            # Schedule completion
            self.schedule_event(
                time=finish_time,
                priority=2,
                event_type="PROCESS_COMPLETE",
                payload={"chamber": chamber}
            )

            print(f"{self.current_time}|PROCESS_START|{None}|{None}|{None}|{None}|{chamber}|{None}|{chamber_state['slot_availability']}")

        # -------------------------------------------
        # 3. Wake dispatcher to continue simulation
        # -------------------------------------------
        # take this out if needed be 
        # self.schedule_dispatch_wake(self.current_time + 1)


    def dispatcher(self, bottle_neck_flag = False, bottle_neck_counter = 0, bottleneck_src=None):
        # for every wafer we scan and see which wafers are ready to be trasnsported
        ready_to_be_processed = self.get_wafers_ready_for_next_step()
        
        # then the next thing to do is to get all the chambers that are ready for a step
        chambers_support = self.get_support_chambers_for_step(ready_to_be_processed)
        
        # then the next thing we need are the robot arms that can potentially support this step.
        # this should return none if the step is a process step
        robot_arms_support = self.get_support_arms_for_step(ready_to_be_processed)
        

        # so then we have the critical brain function 
        self.brain(ready_to_be_processed, chambers_support, robot_arms_support, bottle_neck_flag=bottle_neck_flag, 
                   bottle_neck_counter=bottle_neck_counter, bottleneck_src=bottleneck_src)
    
    def brain(self, ready_wafers, chambers_support, robot_arms_support, bottle_neck_flag=False, bottle_neck_counter=0, bottleneck_src=None):
        """
        Fixed version with atomic reservation/rollback logic.
        """
        arm_queue_map = {
            'EFEM_ARM_A': 'EFEM_ROBOT_QUEUE_ARM_A',
            'EFEM_ARM_B': 'EFEM_ROBOT_QUEUE_ARM_B',
            'VAC_ROBOT1_ARM_A': 'VACROBOT1_ARM_A',
            'VAC_ROBOT1_ARM_B': 'VACROBOT1_ARM_B',
            'VAC_ROBOT2_ARM_A': 'VACROBOT2_ARM_A',
            'VAC_ROBOT2_ARM_B': 'VACROBOT2_ARM_B'
        }
        
        degas1_full = all(x is not None for x in self.nodes_states['Degas1']['slot_availability'])
        degas2_full = all(x is not None for x in self.nodes_states['Degas2']['slot_availability'])

        for wafer_id, route_step in ready_wafers.items():
            if route_step.action != 'transfer':
                continue
            if getattr(self.wafer_states[wafer_id], 'transport_status', None) == 0:
                continue

            degas_rules = {
                "LP1": "Degas1",
                "LP2": "Degas2",
                "LP3": "Degas1",
                "LP4": "Degas2"
            }

            # [Your existing blocking logic...]
            '''
            if ((degas1_full and degas2_full) or ((self.nodes_states[degas_rules[wafer_id.split('_')[0]]]["usage"] != 0)) and (self.wafer_states[wafer_id].location not in ('Degas1','Degas2'))):
                if self.wafer_states[wafer_id].location in ("LP1", "LP2", "LP3", "LP4"):
                    if (wafer_id.split('_')[0] == "LP3" and self.nodes_states["LP1"]["usage"] >= 13) or (wafer_id.split('_')[0] == "LP4" and self.nodes_states["LP2"]["usage"] >= 13):
                        pass
                    else:
                        continue
            '''
            if wafer_id.startswith('LP3'):
    # LP3 can flow once all LP1 wafers are OUT of Degas1
                lp1_wafers_in_degas1 = [w for w in self.nodes_states['Degas1']['slot_availability'] if w and w.startswith('LP1')]
                if len(lp1_wafers_in_degas1) > 0:
                    continue  # Block LP3 until Degas1 is clear of LP1 wafers

            elif wafer_id.startswith('LP4'):
                # LP4 can flow once all LP2 wafers are OUT of Degas2
                lp2_wafers_in_degas2 = [w for w in self.nodes_states['Degas2']['slot_availability'] if w and w.startswith('LP2')]
                if len(lp2_wafers_in_degas2) > 0:
                    continue  # Block LP4 until Degas2 is clear of LP2 wafers

            if (wafer_id.startswith('LP4') and self.nodes_states['Degas2']['usage'] == 0):
                continue
                        
            if bottle_neck_flag and bottleneck_src is not None:
                if self.wafer_states[wafer_id].location != bottleneck_src:
                    continue

            if route_step.dst == "LL" and route_step.src not in ('BUFFER_OUTPUT', 'BufferZone_Output') and not bottle_neck_flag:
                risk, wake_time = self.prevent_buffer_output_from_completing(40, wafer_id)
                if risk:
                    print(f"{self.current_time}|WAFER_WAITING_RISK|{wafer_id}|{route_step.src}|{route_step.dst}|{None}|{None}|{None}|")
                    next_wake = wake_time if wake_time is not None else (self.current_time + 5)

                    if sum([1 for val in self.nodes_states['BUFFER_OUTPUT']['slot_availability'] if val is not None]) == 2: 
                        self.schedule_event(
                            time=next_wake,
                            priority=0,
                            event_type="FIND_BOTTLENECK",
                            payload={"chamber": "BUFFER_OUT"}
                        )
                        break
                    else:
                        continue

            if bottle_neck_flag:
                bottle_neck_counter += 1
                
            candidate_chambers = chambers_support.get(wafer_id, [])
            candidate_arms = robot_arms_support.get(wafer_id, [])

            if not candidate_chambers:
                continue

            # Chamber selection logic
            if isinstance(candidate_chambers, str) and candidate_chambers.startswith('LP'):
                chosen_chamber = candidate_chambers
            elif isinstance(candidate_chambers, str):
                chosen_chamber = candidate_chambers
            else:
                idle_chambers = [c for c in candidate_chambers if self.nodes_states[c]['condition'] == 'IDLE']
                chambers_to_consider = idle_chambers if idle_chambers else candidate_chambers

                scored = []
                for chamber in chambers_to_consider:
                    state = self.nodes_states[chamber]
                    slot_capacity = len(state['slot_availability'])
                    used_slots = sum(1 for x in state['slot_availability'] if x is not None)
                    free_slots = slot_capacity - used_slots

                    if free_slots <= 0:
                        continue

                    ready_q_len = len(state.get('reserved_by', []))
                    usage = state.get('usage', 0)

                    if ready_q_len != 0 and ready_q_len < slot_capacity:
                        score = (-used_slots, -ready_q_len, usage)
                    else:
                        score = (-used_slots, ready_q_len, usage)
                    scored.append((score, chamber))

                if not scored:
                    continue

                _, chosen_chamber = min(scored)

            state = self.nodes_states[chosen_chamber]

            # === CRITICAL FIX: Check arm availability BEFORE making any reservations ===
            chosen_arm = None
            best_len = None
            for arm in candidate_arms:
                if self.arm_busy_until[arm] > self.current_time:
                    continue

                qname = arm_queue_map.get(arm)
                if qname is None:
                    continue
                q = getattr(self, qname)
                l = len(q)
                if best_len is None or l < best_len:
                    best_len = l
                    chosen_arm = arm

            # If no arm available, DON'T make reservation - just skip this wafer
            if chosen_arm is None:
                print(f"{self.current_time}|WAFER_WAITING_ARM|{wafer_id}|{self.wafer_states[wafer_id].location}|{chosen_chamber}|{None}|{None}|{None}|{None}")
                continue

            # === Now we have a valid arm, proceed with reservation ===
            
            # Clear any OLD reservations for this wafer from OTHER chambers
            for chamber, st in self.nodes_states.items():
                if chamber == chosen_chamber:
                    continue  # Don't clear from the chamber we're about to reserve
                
                if 'reserved_slots' in st:
                    for i, r in enumerate(st['reserved_slots']):
                        if r == wafer_id:
                            st['reserved_slots'][i] = None
                
                if 'reserved_by' in st and wafer_id in st['reserved_by']:
                    st['reserved_by'].remove(wafer_id)

            # Ensure reservation structures exist
            if 'reserved_slots' not in state:
                state['reserved_slots'] = [None] * len(state['slot_availability'])

            # Find free slot in chosen chamber
            reserved_index = None
            for i, (avail, resv) in enumerate(zip(state['slot_availability'], state['reserved_slots'])):
                if (avail is None and resv is None) or (resv == wafer_id):
                    state['reserved_slots'][i] = wafer_id
                    reserved_index = i
                    break

            if reserved_index is None:
                print(f"{self.current_time}|WAFER_WAITING_SLOT|{wafer_id}|{self.wafer_states[wafer_id].location}|{chosen_chamber}|{None}|{None}|{None}|{state.get('reserved_by', [])}")
                continue

            # Add to demand tracking (only if not already present)
            if 'reserved_by' not in state:
                state['reserved_by'] = []
            if wafer_id not in state['reserved_by']:
                state['reserved_by'].append(wafer_id)

            # === All preconditions satisfied, commit the move ===
            
            # Mark wafer as in-transit
            self.wafer_states[wafer_id].transport_status = 0

            # Enqueue move
            qname = arm_queue_map[chosen_arm]
            getattr(self, qname).append((wafer_id, route_step.src, chosen_chamber))

            # Schedule arrival
            travel_time = self.times.get('transport', 7)
            self.arm_busy_until[chosen_arm] = self.current_time + travel_time

            ev_payload = {
                'wafer_id': wafer_id,
                'src': route_step.src,
                'dst': chosen_chamber,
                'arm': chosen_arm,
                'reserved_index': reserved_index
            }
            self.schedule_event(
                self.current_time + travel_time, 
                priority=1,
                event_type='ROBOT_MOVE_COMPLETE', 
                payload=ev_payload
            )

            print(f"{self.current_time}|WAFER_ASSIGNMENT|{wafer_id}|{self.wafer_states[wafer_id].location}|{chosen_chamber}|{chosen_arm}|{None}|{reserved_index}|{None}")

            if wafer_id in self.already_reserved:
                self.already_reserved.remove(wafer_id)

            if bottle_neck_counter == 2:
                break

    def schedule_dispatch_wake(self, wake_time=None):
        wake_time = wake_time or self.current_time + 1  # default small delta
        # only add if no DISPATCH_WAKE at this exact time
        if not any(ev.event_type == "DISPATCH_WAKE" and ev.time == wake_time for ev in self.event_queue):
            hq.heappush(self.event_queue, Event(time=wake_time, priority=0, event_type="DISPATCH_WAKE", payload={}))


    def prevent_buffer_output_from_completing(self, horizon, wafer):
        """
        Returns (risk_bool, suggested_wake_time_or_None).
        risk_bool True  -> a blocking will occur within `horizon`.
        suggested_wake_time -> earliest chamber completion time that might free BO (use to schedule next wake).
        """
        # we also need to check if that degas chamber even has available slots for the wafer to go to!
        gas_map = {'LP1':'Degas1', 'LP2':'Degas2', 'LP3':'Degas1', 'LP4':'Degas2'}
        
        target_degas = gas_map[wafer.split('_')[0]]

        # if the degas chamber does not have slots available and the wafer currently in the lp
        if self.nodes_states[target_degas]['condition'] == 'BUSY' or (self.nodes_states[target_degas]['usage'] != 0 and self.nodes_states[target_degas]['slot_availability'][int(wafer.split('_')[1]) - 1] is not None and self.wafer_states[wafer].location.startswith('LP')):
            return True, 10

        # add a quick check to make sure that we do not return as a risk if both load locks are empty 
        llA_free = all(slot is None for slot in self.nodes_states["LLA"]["slot_availability"])
        llB_free = all(slot is None for slot in self.nodes_states["LLB"]["slot_availability"])

        # If BOTH loadlocks have at least one free slot → no reason to block upstream
        if llA_free and llB_free:
            return False, None
        # 1) count free buffer_output slots (slot_availability should be a list-like)
        bo_slots = list(self.nodes_states["BUFFER_OUTPUT"]['slot_availability'])
        free_slots = sum(1 for v in bo_slots if v is None)

        # If already full -> immediate risk
        if free_slots == 0:
            return True, self.current_time + 1.0  # wake soon to re-check

        # 2) For each PVD chamber, check if it will finish within horizon
        #    chamber_busy_until stores absolute finish times (or not present if idle)
        # collect upcoming finish times that are <= current_time + horizon
        soon_finishes = []
        for pvd_chamber in self.PVD:
            finish_time = self.chamber_busy_until.get(pvd_chamber, None)
            if finish_time is None:
                continue
            # if it finishes within horizon, it will try to move into BUFFER_OUTPUT soon
            if finish_time <= self.current_time + horizon:
                soon_finishes.append(finish_time)

        # Sort ascending, subtract predicted arrivals from free_slots
        soon_finishes.sort()
        for t in soon_finishes:
            free_slots -= 1
            if free_slots <= 0:
                # risk: we will run out of free slots before horizon
                # suggest wake at the earliest finish time (t) + small epsilon
                return True, t + 0.001

        # no risk detected
        # optionally return earliest future finish to schedule a re-check (if any)
        if soon_finishes:
            return False, soon_finishes[0] + 0.001
        else:
            return False, None

        

    def get_wafers_ready_for_next_step(self):
        ready_wafers = {}
        for (wafer_id, wafer) in self.wafer_states.items():
            if wafer_id in self.completed_wafers:
                continue
            if wafer.get_wafer_state()['transport_status'] == 1:
                current_step = wafer.grab_current_step()

                if current_step.action =='transfer':
                    prev_chamber = wafer.location
                    if self.nodes_states[prev_chamber]['condition'] == 'IDLE':
                        ready_wafers[wafer_id] = current_step
        return ready_wafers 
    
    def get_support_chambers_for_step(self, ready_wafers):
        '''
            So we need the following. 
            1. All we need to do here is return the chambers that can actually support this step 
            - This would always return two chambers 
            - The decision for what is available and what is not should be considerd 
        '''
        result = defaultdict(list)
        for (wafer_id, route_step) in ready_wafers.items():
            map_buffer = {'BufferZone_Input':'BUFFER_INPUT', 'BufferZone_Output':'BUFFER_OUTPUT'}
            chamber_type = map_buffer.get(route_step.dst, route_step.dst)
            if route_step.action == 'transfer':
                if chamber_type.startswith('LP'):
                    possible_sources = chamber_type
                elif chamber_type == 'DEGAS':
                    wafer_origin = wafer_id.split('_')[0]
                    possible_sources = self.loadport_to_degas[wafer_origin]
                else:
                    possible_sources = [name for name, attrs in self.nodes_states.items() if attrs['type'] == chamber_type]
                result[wafer_id] = possible_sources
            else:
                result[wafer_id] = self.wafer_states[wafer_id].location # just return the eact location  
                continue
        return result
    
    def get_support_arms_for_step(self, ready_wafers):
        '''
            This should just look at what robot arms can support this step
            Should return 
            {'wafer_id':[Arm1, Arm2]} --> None if the step is a process step 
        '''
        hash = {'LP':'LP1', 
                'LL':'LLA',
                'DEGAS':'Degas1',
                'CLEAN':'Clean1',
                'TI':'TI_CH1',
                'NI':'NI_CH1',
                'CU':'CU_CH1',
                'BufferZone_Input':'BUFFER_INPUT',
                'BufferZone_Output':'BUFFER_OUTPUT'}
        
        result = defaultdict(list)
        for (wafer_id, route_step) in ready_wafers.items():
            # first check is it is a process step
           
            
            
            if route_step.step_type == 'process':
                result[wafer_id] = None
            else:
                # destination will always be a type so we need to map the types to the an actual 
                dest = hash.get(route_step.dst, route_step.dst)
                source = hash.get(route_step.src, route_step.src)

                
                try:
                    path_1, path_2 = nx.all_shortest_paths(G=self.system,source=source, target=dest)
                except:
                    raise ValueError(f'A very specific bad thing happened route_step.dst = {route_step.dst}, dest= {dest}, source = {source}')
                # the arm always appears on the second one 
                # this should always return a path with the robot at index one, and should return two paths always 
                robot_arm_1 = path_1[1]
                robot_arm_2 = path_2[1]

                # then we just append this to the result 
                result[wafer_id] = [robot_arm_1, robot_arm_2]

        return result


            
    def run(self):
        # we need to ensure when we pop from the event queeu we have a memory of the last one 
        # if the last event was a disaptch wake, and the current one also is we skip this one
        while self.event_queue and len(self.completed_wafers) != 100:
            
            event = hq.heappop(self.event_queue)

            # print(event)

        
        
            self.current_time = event.time

            

            self.handle_event(event)



        # a condition to wake the dispatcher up if not everything is returned to the load port




if __name__ == '__main__':
    graph = LYRA(name = 'Lyra')
    p = Parser(wafer_recipe='LYRA/process_files/TI_CU/TI_CU_FOUR.json', system_graph=graph)
    d = DES(system=graph, parser=p)
    d.run()

    
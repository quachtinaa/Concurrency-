// Tina Quach
// 1002225646
// CSE-3320-003

/* Copyright (c) 2025 Trevor Bakker
*
* This program is free software: you can redistribute it and/or modify
* it under the terms of the GNU General Public License as published by
* the Free Software Foundation, either version 3 of the License, or
* (at your option) any later version.
*
* This program is distributed in the hope that it will be useful,
* but WITHOUT ANY WARRANTY; without even the implied warranty of
* MERCHANTABILTY or FITNESS FOR A PARTICULAR PURPOSE.  See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU General Public License
* along with this program.  If not, see <http://www.gnu.org/license/>.
*/

#define _GNU_SOURCE

#include <pthread.h>
#include <semaphore.h>
#include <unistd.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <errno.h>
#include <assert.h>
#include <time.h>

/*** Constants that define parameters of the simulation ***/

#define MAX_RUNWAY_CAPACITY 2    /* Number of aircraft that can use runway simultaneously */
#define CONTROLLER_LIMIT 8       /* Number of aircraft the controller can manage before break */
#define MAX_AIRCRAFT 1000        /* Maximum number of aircraft in the simulation */
#define FUEL_MIN 20             /* Minimum fuel reserve in seconds */
#define FUEL_MAX 60           /* Maximum fuel reserve in seconds */
#define EMERGENCY_TIMEOUT 30     /* Max wait time for emergency aircraft in seconds */
#define DIRECTION_SWITCH_TIME 5  /* Time required to switch runway direction */
#define DIRECTION_LIMIT 3        /* Max consecutive aircraft in same direction */
#define CONSECUTIVE_TYPE_LIMIT 4

#define COMMERCIAL 0
#define CARGO 1
#define EMERGENCY 2

#define NORTH 0
#define SOUTH 1
#define EAST  2
#define WEST  4

/* Runway mutex and condition variable */
static pthread_mutex_t runway_lock;
static pthread_cond_t empty_runway;

/* basic information about simulation.  they are printed/checked at the end 
 * and in assert statements during execution. 
 */
static int aircraft_on_runway = 0;       /* Total number of aircraft currently on runway */
static int commercial_on_runway = 0;     /* Total number of commercial aircraft on runway */
static int cargo_on_runway = 0;          /* Total number of cargo aircraft on runway */
static int emergency_on_runway = 0;      /* Total number of emergency aircraft on runway */

static int current_direction = NORTH;    /* Current runway direction (NORTH or SOUTH) */
static int consecutive_direction = 0;    /* Consecutive aircraft in current direction */

static int aircraft_since_break = 0;     /* Aircraft processed since last controller break */
static int controller_on_break = 0; // 0 = controller is available, 1 = controller is on break*/
static int consecutive_type = 0;
static int last_type = -1;

/* variables so we know if there are aircrafts waiting for NORTH or SOUTH
so the controller knows whether a switch is needed */
static int waiting_for_north = 0;
static int waiting_for_south = 0;

/* additional waiting counters for types */
static int waiting_commercial = 0;
static int waiting_cargo = 0;
static int waiting_emergency = 0;
static int waiting_fuel_emergency = 0;
static int emergencies_served_since_normal = 0;

typedef struct 
{
  int arrival_time;         // time between the arrival of this aircraft and the previous aircraft
  int runway_time;          // time the aircraft needs to spend on the runway
  int aircraft_id;
  int aircraft_type;        // COMMERCIAL, CARGO, or EMERGENCY
  int fuel_reserve;         // Randomly assigned fuel reserve (FUEL_MIN to FUEL_MAX seconds)
  time_t arrival_timestamp; // timestamp when aircraft thread was created
  int fuel_emergency; // 0 = normal, 1 = fuel emergency
} aircraft_info;

// prototypes
void fuel_emergency_enter(aircraft_info *ai);
void emergency_enter(aircraft_info *ai);

//queue variables
static aircraft_info* waiting_queue[MAX_AIRCRAFT]; // stores type of aircraft waiting to enter
static int queue_start = 0;
static int queue_end = 0;

/*
 * Function: enqueue_waiting 
 * Parameters: aircraft_info *ai - pointer referencing to the aircraft information struct
 * Returns: void
 * Description: Adds the aircraft type to the waiting queue 
 */
static void enqueue_waiting(aircraft_info *ai)
{
  waiting_queue[queue_end] = ai;
  queue_end = (queue_end + 1) % MAX_AIRCRAFT;
}

/*
 * Function: peek_queue
 * Parameters: none
 * Returns: int
 * Description: Peeks at the front of the waiting queue to determine which aircraft type is next in
 * line to enter the runway 
 */
static aircraft_info* peek_queue()
{
  if (queue_start == queue_end)
  {
    return NULL; // empty queue
  }
  
  return waiting_queue[queue_start];
}

/* 
 * Function: is_in_front
 * Parameters: aircraft_info *ai that references to aircraft info structure
 * Returns: int
 * Description: checks if the given aircraft is at the front 
 */
static int is_in_front(aircraft_info *ai)
{
  return peek_queue() == ai;
}

/*
 * Function: dequeue_waiting
 * Parameters: none
 * Returns: void
 * Description: Removes the aircraft type at the front of the waiting queue
 */
static void dequeue_waiting()
{
  if (queue_start != queue_end)
  {
    queue_start = (queue_start + 1) % MAX_AIRCRAFT;
  }
}

/*
 * Function: remove_from_queue
 * ParametersL ai - pointer to the aircraft_info that we want to remove
 * Returns: void
 * Description: removes the aircraft from the waiting queue if not in front 
 * Note: caller must hold runway_lock */
static void remove_from_queue(aircraft_info *ai)
{
  if (queue_start == queue_end) 
    return; // empty queue

  int i = queue_start;
  int found = 0;

  // find the element
  while (i != queue_end)
  {
    if (waiting_queue[i] == ai)
    {
      found = 1;
      break;
    }
    i = (i + 1) % MAX_AIRCRAFT;
  }

  if (!found) // not found
    return;

  // shift elements after i left by one position
  int read = (i + 1) % MAX_AIRCRAFT;
  int write = i;
  while (read != queue_end)
  {
    waiting_queue[write] = waiting_queue[read];
    write = (write + 1) % MAX_AIRCRAFT;
    read = (read + 1) % MAX_AIRCRAFT;
  }

  // move queue_end back one position
  queue_end = (queue_end - 1 + MAX_AIRCRAFT) % MAX_AIRCRAFT;
}

/* 
 * Function: time_elapsed 
 * Parameters: ai - pointer to aircraft_info structure representing aircraft
 * Returns: int
 * Descrption: Calculates the difference between the current time and the aircraft's recorded 
 * arrival timestamp*/
static int time_elapsed(aircraft_info *ai) 
{
  return (int)difftime(time(NULL), ai->arrival_timestamp);
}

/* 
 * Function: initialize
 * Parameters: 
 *  aircraft_info - pointer to aircraft information structure
 *  filename - input file containing aircraft data
 * Returns: int
 * Description: initializes global synchronization variables, counters,
 *  and loads aircraft information from input file. This function sets up
 *  the simulation before the aircraft threads start
 */
static int initialize(aircraft_info *ai, char *filename) 
{
  aircraft_on_runway    = 0;
  commercial_on_runway  = 0;
  cargo_on_runway       = 0;
  emergency_on_runway   = 0;
  aircraft_since_break  = 0;
  current_direction     = NORTH;
  consecutive_direction = 0;

  /* initialize synchronziation variables */
  pthread_mutex_init(&runway_lock, NULL);
  pthread_cond_init(&empty_runway, NULL);

  /* seed random number generator for fuel reserves */
  srand(time(NULL));

  /* Read in the data file and initialize the aircraft array */
  FILE *fp;

  if((fp=fopen(filename, "r")) == NULL) 
  {
    printf("Cannot open input file %s for reading.\n", filename);
    exit(1);
  }

  int i = 0;
  char line[256];
  while (fgets(line, sizeof(line), fp) && i < MAX_AIRCRAFT) 
  {
    /* Skip comment lines and empty lines */
    if (line[0] == '#' || line[0] == '\n' || line[0] == '\r') {
      continue;
    }
    
    /* Parse the line */
    if (sscanf(line, "%d%d%d", &(ai[i].aircraft_type), &(ai[i].arrival_time), 
               &(ai[i].runway_time)) == 3) {
      /* Assign random fuel reserve between FUEL_MIN and FUEL_MAX */
      ai[i].fuel_reserve = FUEL_MIN + (rand() % (FUEL_MAX - FUEL_MIN + 1));
      i = i + 1;
    }
  }

  fclose(fp);
  return i;
}

/* 
 * Function: take_break
 * Parameters: none
 * Returns: void
 * Description: code executed by the controller to simulate taking a break
 */
__attribute__((unused)) static void take_break() 
{
  printf("The air traffic controller is taking a break now.\n");
  sleep(5);
  assert( aircraft_on_runway == 0 );
  aircraft_since_break = 0;
}

/*
 * Function: switch_direction
 * Parameters: none
 * Return: void
 * Description: switches the runway direction between NORTH and SOUTH
 */
__attribute__((unused)) static void switch_direction()
{
  printf("Switching runway direction from %s to %s\n",
         current_direction == NORTH ? "NORTH" : "SOUTH",
         current_direction == NORTH ? "SOUTH" : "NORTH");
  
  assert( aircraft_on_runway == 0 );  // Runway must be empty to switch
  
  sleep(DIRECTION_SWITCH_TIME);
  
  current_direction = (current_direction == NORTH) ? SOUTH : NORTH;
  consecutive_direction = 0;
  
  printf("Runway direction switched to %s\n",
         current_direction == NORTH ? "NORTH" : "SOUTH");
}

/* 
 * Function: check_fuel_emergency
 * Parameters: none
 * Returns: int
 * Description: determine if any aircraft have declared a fuel emergency and are waiting for runway 
 * access
 * 1 = there is at least one waiting 
 * 0 - otherwise
 */
static int check_fuel_emergency()
{
  return waiting_fuel_emergency > 0;
}

/*
 * Function: can_enter_runway
 * Parameters: ai - pointer to aircraft_info structure representing aircraft
 * Return: int
 * Description: checks whether an aircraft can access the runway according to the following rules: 
 * - Controller not on break
 * - Runway capacity not exceeded
 * - Aircraft type matches current runway direction
 * - No mixing of commercial and cargo 
 * - Fuel emergencies have highest priority and emergencies second priority over normal 
 * - Includes fairness rules for consecutive same-type aircraft 
 */
static int can_enter_runway(aircraft_info *ai) 
{
  if (controller_on_break) 
    return 0;
  if (aircraft_on_runway >= MAX_RUNWAY_CAPACITY) 
    return 0;

  // direction check for normal types
  if (ai->aircraft_type == COMMERCIAL && current_direction != NORTH) 
    return 0;
  if (ai->aircraft_type == CARGO && current_direction != SOUTH) 
    return 0;

  // do not mix 
  if (ai->aircraft_type == COMMERCIAL && cargo_on_runway > 0) 
    return 0;
  if (ai->aircraft_type == CARGO && commercial_on_runway > 0) 
    return 0;

  // if fuel or emergency, allow (fuel > emergency > normal)
  if (ai->fuel_emergency)
    return 1;
  if (ai->aircraft_type == EMERGENCY)
    return 1;

  // now to include fairness where too many of same type, and other side waiting
  if (!ai->fuel_emergency && last_type == ai->aircraft_type && consecutive_type >= 
    CONSECUTIVE_TYPE_LIMIT) 
  {
    if ((ai->aircraft_type == COMMERCIAL && waiting_for_south > 0) 
      || (ai->aircraft_type == CARGO && waiting_for_north > 0)) 
    {
      return 0;
    }
  }

  // direction switching enforcement
  if (consecutive_direction >= DIRECTION_LIMIT) 
  {
    if (current_direction == NORTH && waiting_for_south > 0) 
      return 0;
    if (current_direction == SOUTH && waiting_for_north > 0) 
      return 0;
  }

  // if any fuel emergencies waiting, normal shouldn't jump in front
  if (check_fuel_emergency())
    return 0;

  // default - allow normal if we reach here
  return 1;
}

/* 
 * Function: can_enter_emergency
 * Parameters: ai - pointer to aircraft_info structure representing aircraft
 * Return: int
 * Description: checks whether an emergency aircraft can access the runway according to 
 * following rules: 
 *  - Controller not on break
 *  - Runway capacity not excedded
 *  - Emergency aircraft doesn't violate mixing rules
 *  - Prevents starvation of normal aircrafts 
 */
static int can_enter_emergency(aircraft_info *ai) 
{
  /* basic constraints */
  if (controller_on_break) 
    return 0;
  if (aircraft_on_runway >= MAX_RUNWAY_CAPACITY) 
    return 0;

  /* emergencies must not violate mixing rules */
  if ((current_direction == NORTH && cargo_on_runway > 0) ||
      (current_direction == SOUTH && commercial_on_runway > 0))
    return 0;

  /* prevent emergency chaining starvation where normal planes are waiting */
  if (emergencies_served_since_normal > 0) 
  {
    int normal_waiting = (waiting_commercial + waiting_cargo) > 0;
    if (normal_waiting && !ai->fuel_emergency && waiting_fuel_emergency == 0) 
    {
      return 0;
    }
  }

  // otherwise allow emergency
  return 1;
}

/* 
 * Function: controller_thread
 * Parameters: arg - void pointer, can be NULL
 * Returns: void* 
 * Description: monitors the runway state including:
 *  - Taking breaks after handling a set number of aircrafts
 *  - Switching runway direction
 */
void *controller_thread(void *arg) 
{
  // Suppress the warning for now
 (void)arg;

  printf("The air traffic controller arrived and is beginning operations\n");

  /* Loop while waiting for aircraft to arrive. */
  while (1) 
  {
    // lock the runway
    pthread_mutex_lock(&runway_lock); 

    /* after managing 8 aircraft operations (CONTROLLER_LIMIT) and no aircrafts on 
    runway, take a break */
    if (aircraft_since_break >= CONTROLLER_LIMIT)
    {
      controller_on_break = 1;

      // wait for runway empty
      if (aircraft_on_runway == 0)
      {
        printf("Controller taking a break....\n");
        pthread_mutex_unlock(&runway_lock); // unlock while sleeping
        take_break();
        pthread_mutex_lock(&runway_lock); // lock again after break

        // reset the aircraft count and controller
        aircraft_since_break = 0;
        controller_on_break = 0;
        printf("Controller back from break.\n");

        pthread_cond_broadcast(&empty_runway); // wake all waiting aircraft
      }
    }

    /* direction switching -> only consider switching when it is empty */
    if (aircraft_on_runway == 0) 
    {
      if (current_direction == NORTH && waiting_for_south > 0) 
      {
        pthread_mutex_unlock(&runway_lock);
        switch_direction();
        pthread_mutex_lock(&runway_lock);
        pthread_cond_broadcast(&empty_runway);
      } 
      else if (current_direction == SOUTH && waiting_for_north > 0) 
      {
        pthread_mutex_unlock(&runway_lock);
        switch_direction();
        pthread_mutex_lock(&runway_lock);
        pthread_cond_broadcast(&empty_runway);
      }
      else 
      {
        /* also consider switching if there are no current-direction waiters but opposite exists */
        if (current_direction == NORTH && waiting_for_north == 0 && waiting_for_south > 0) 
        {
          pthread_mutex_unlock(&runway_lock);
          switch_direction();
          pthread_mutex_lock(&runway_lock);
          pthread_cond_broadcast(&empty_runway);
        } 
        else if (current_direction == SOUTH && waiting_for_south == 0 && waiting_for_north > 0) 
        {
          pthread_mutex_unlock(&runway_lock);
          switch_direction();
          pthread_mutex_lock(&runway_lock);
          pthread_cond_broadcast(&empty_runway);
        }
      }
    }

    /* wake up waiting threads to re-evaluate priority decisions */
    pthread_cond_broadcast(&empty_runway);
    pthread_mutex_unlock(&runway_lock); 
    
    /* Allow thread to be cancelled */
    pthread_testcancel();
    usleep(100000); // 100ms sleep to prevent busy waiting
  }

  pthread_exit(NULL);
}

/*
 * Function: commercial_enter
 * Parameter: arg - pointer to an aircraft_info structure
 * Returns: void
 * Description: code executed by a commercial aircraft to enter the runway.
 */
void commercial_enter(aircraft_info *arg) 
{
  // Suppress the compiler warning
  (void)arg;

  pthread_mutex_lock(&runway_lock);

  // mark this commercial - it prefers NORTH
  waiting_for_north++;
  waiting_commercial++;

  // add to queue if not already waiting
  enqueue_waiting(arg);

  /* Wait until both: - it's at front of FIFO and - can_enter_runway returns true.
     But fuel emergency detection can interrupt waiting. */
  while (!is_in_front(arg) || !can_enter_runway(arg)) 
  {
    /* check fuel emergency condition */
    if (!arg->fuel_emergency && time_elapsed(arg) >= arg->fuel_reserve) 
    {
      arg->fuel_emergency = 1;
      /* handle fuel emergency path */
      pthread_mutex_unlock(&runway_lock);
      fuel_emergency_enter(arg);
      return;
    }
    pthread_cond_wait(&empty_runway, &runway_lock);
  }

  /* dequeue and update counters */
  dequeue_waiting();
  waiting_commercial--;
  waiting_for_north--;

  aircraft_on_runway++;
  aircraft_since_break++;
  consecutive_type = (last_type == COMMERCIAL)? consecutive_type + 1 :1;
  last_type = COMMERCIAL;
  commercial_on_runway++;

  emergencies_served_since_normal = 0;

  pthread_cond_broadcast(&empty_runway);
  pthread_mutex_unlock(&runway_lock);
}

/*
 * Function: commercial_enter
 * Parameter: ai - pointer to an aircraft_info structure
 * Returns: void
 * Description: Code executed by a cargo aircraft to enter the runway.
 */
void cargo_enter(aircraft_info *ai) 
{
  (void)ai;

  pthread_mutex_lock(&runway_lock);

  // mark this cargo- it prefers SOUTH
  waiting_for_south++;
  waiting_cargo++;
  
  // add to waiting queue
  enqueue_waiting(ai);

  while (!is_in_front(ai) || !can_enter_runway(ai)) 
  {
    if (!ai->fuel_emergency && time_elapsed(ai) >= ai->fuel_reserve) 
    {
      ai->fuel_emergency = 1;
      pthread_mutex_unlock(&runway_lock);
      fuel_emergency_enter(ai);
      return;
    }
    pthread_cond_wait(&empty_runway, &runway_lock);
  }
  dequeue_waiting();
  waiting_cargo--;
  waiting_for_south--;

  aircraft_on_runway++;
  aircraft_since_break++;
  consecutive_type = (last_type == CARGO)? consecutive_type + 1 : 1;
  last_type = CARGO;
  cargo_on_runway++;

  emergencies_served_since_normal = 0;

  pthread_cond_broadcast(&empty_runway);
  pthread_mutex_unlock(&runway_lock);
}

/*
 * Function: emergency_enter
 * Parameter: ai - pointer to an aircraft_info structure
 * Returns: void
 * Description: Code executed by an emergency aircraft to enter the runway.
 */
void emergency_enter(aircraft_info *ai) 
{
  (void)ai;

  pthread_mutex_lock(&runway_lock);

  // add to queue if not already waiting
  enqueue_waiting(ai);
  waiting_emergency++;

  while (!is_in_front(ai) || !can_enter_emergency(ai) || controller_on_break) 
  {
      // promote to fuel emergency if time exceeded
      if (!ai->fuel_emergency && time_elapsed(ai) >= ai->fuel_reserve) 
      {
          ai->fuel_emergency = 1;
          pthread_mutex_unlock(&runway_lock);
          fuel_emergency_enter(ai);
          return;
      }

      pthread_cond_wait(&empty_runway, &runway_lock);
  }

  // now it's allowed: dequeue and update counters
  dequeue_waiting();
  waiting_emergency--;

  aircraft_on_runway++;
  aircraft_since_break++;
  consecutive_type = (last_type == EMERGENCY) ? consecutive_type + 1 : 1;
  last_type = EMERGENCY;
  emergency_on_runway++;
  ai->fuel_emergency = 0;

  emergencies_served_since_normal++;

  printf(">>> Emergency aircraft %d ENTERS RUNWAY\n", ai->aircraft_id);

  pthread_cond_broadcast(&empty_runway);
  pthread_mutex_unlock(&runway_lock);
}

/*
 * Function: fuel_emergency_enter
 * Parameters: ai - pointer to an aircraft_info structure
 * Returns: void
 * Description: Code executed by an aircraft that's running low on fuel to enter or advance in 
 * priority
 */
void fuel_emergency_enter(aircraft_info *ai)
{
    pthread_mutex_lock(&runway_lock);

    // Remove from queue
    remove_from_queue(ai);

    // Adjust waiting counters
    if (ai->aircraft_type == COMMERCIAL) 
    { 
        if (waiting_commercial > 0) waiting_commercial--; 
        if (waiting_for_north > 0) waiting_for_north--; 
    }
    else if (ai->aircraft_type == CARGO) 
    { 
        if (waiting_cargo > 0) waiting_cargo--;
        if (waiting_for_south > 0) waiting_for_south--; 
    }
    else // emergency
    { 
        if (waiting_emergency > 0) waiting_emergency--; 
    }

    if (waiting_fuel_emergency > 0) waiting_fuel_emergency--;

    // Wait until runway is available and mixing rules allow it
    while (aircraft_on_runway >= MAX_RUNWAY_CAPACITY || 
           controller_on_break || 
           (ai->aircraft_type == COMMERCIAL && cargo_on_runway > 0) ||
           (ai->aircraft_type == CARGO && commercial_on_runway > 0))
    {
        pthread_cond_wait(&empty_runway, &runway_lock);
    }

    // Enter runway
    aircraft_on_runway++;
    aircraft_since_break++;
    consecutive_type = (last_type == ai->aircraft_type) ? consecutive_type + 1 : 1;
    last_type = ai->aircraft_type;

    if (ai->aircraft_type == COMMERCIAL) commercial_on_runway++;
    else if (ai->aircraft_type == CARGO) cargo_on_runway++;
    else emergency_on_runway++;

    ai->fuel_emergency = 0;
    emergencies_served_since_normal = 0;

    printf(">>> Aircraft %d ENTERS RUNWAY DUE TO FUEL EMERGENCY\n", ai->aircraft_id);

    // Wake up other waiting aircraft in case runway is free
    pthread_cond_broadcast(&empty_runway);
    pthread_mutex_unlock(&runway_lock);
}

/* 
 * Function: use_runway
 * Parameters: t - time spent on runway
 * Return: void
 * Description: simulates an aircraft occupying the runway for a specified amount of time t
 */
static void use_runway(int t) 
{
  sleep(t);
}

/*
 * Function: commercial_leave
 * Parameters: none
 * Returns: void
 * Description: Code executed by a commercial aircraft when leaving the runway.. 
 */
static void commercial_leave() 
{
  pthread_mutex_lock(&runway_lock);

  aircraft_on_runway--;
  commercial_on_runway--;
  consecutive_direction++;

  // broadcast so waiting aircrafts can recheck conditions
  pthread_cond_broadcast(&empty_runway);
  pthread_mutex_unlock(&runway_lock);
}

/*
 * Function: cargo_leave
 * Parameters: none
 * Returns: void
 * Description: Code executed by a cargo aircraft when leaving the runway.. 
 */
static void cargo_leave() 
{
  pthread_mutex_lock(&runway_lock);

  aircraft_on_runway--;
  cargo_on_runway--;
  consecutive_direction++;

  // broadcast so waiting aircrafts can recheck conditions
  pthread_cond_broadcast(&empty_runway);
  pthread_mutex_unlock(&runway_lock);
}

/*
 * Function: emergency_leave
 * Parameters: none
 * Returns: void
 * Description: Code executed by an emergency aircraft when leaving the runway. 
 */
static void emergency_leave() 
{
  pthread_mutex_lock(&runway_lock);

   aircraft_on_runway--;
  emergency_on_runway--;
  consecutive_direction++;

  /* after an emergency leaves we still might want to allow a normal aircraft,
     so broadcast to wake all waiting threads */

  // broadcast so waiting aircrafts can recheck conditions
  pthread_cond_broadcast(&empty_runway);
  pthread_mutex_unlock(&runway_lock);
}

/*
 * Function: commercial_aircraft
 * Parameters: *ai_ptr - pointer to aircraft_info structure (the commercial aircraft)
 * Returns: void* (pthreads)
 * Description: Simulates the behavior of a commercial aircraft thread 
 */
void* commercial_aircraft(void *ai_ptr) 
{
  aircraft_info *ai = (aircraft_info*)ai_ptr;
  
  /* Record arrival time for fuel tracking */
    ai->arrival_timestamp = time(NULL);

  /* Request runway access */
  commercial_enter(ai);

  printf("Commercial aircraft %d (fuel: %ds) is now on the runway (direction: %s)\n", 
         ai->aircraft_id, ai->fuel_reserve,
         current_direction == NORTH ? "NORTH" : "SOUTH");

  assert(aircraft_on_runway <= MAX_RUNWAY_CAPACITY && aircraft_on_runway >= 0);
  assert(commercial_on_runway >= 0 && commercial_on_runway <= MAX_RUNWAY_CAPACITY);
  assert(cargo_on_runway >= 0 && cargo_on_runway <= MAX_RUNWAY_CAPACITY);
  assert(emergency_on_runway >= 0 && emergency_on_runway <= MAX_RUNWAY_CAPACITY);
  assert(cargo_on_runway == 0 ); // Commercial and cargo cannot mix
  
  /* Use runway  --- do not make changes to the 3 lines below*/
  printf("Commercial aircraft %d begins runway operations for %d seconds\n", 
         ai->aircraft_id, ai->runway_time);
  use_runway(ai->runway_time);
  printf("Commercial aircraft %d completes runway operations and prepares to depart\n", 
         ai->aircraft_id);

  /* Leave runway */
  commercial_leave();  

  printf("Commercial aircraft %d has cleared the runway\n", ai->aircraft_id);

  if (!(aircraft_on_runway <= MAX_RUNWAY_CAPACITY && aircraft_on_runway >= 0)) {
    printf("ASSERT FAILURE: aircraft_on_runway=%d (should be 0-%d)\n", aircraft_on_runway, MAX_RUNWAY_CAPACITY);
    printf("Runway state: commercial=%d, cargo=%d, emergency=%d, direction=%s\n", 
           commercial_on_runway, cargo_on_runway, emergency_on_runway,
           current_direction == NORTH ? "NORTH" : "SOUTH");
  }
  assert(aircraft_on_runway <= MAX_RUNWAY_CAPACITY && aircraft_on_runway >= 0);
  assert(commercial_on_runway >= 0 && commercial_on_runway <= MAX_RUNWAY_CAPACITY);
  assert(cargo_on_runway >= 0 && cargo_on_runway <= MAX_RUNWAY_CAPACITY);
  assert(emergency_on_runway >= 0 && emergency_on_runway <= MAX_RUNWAY_CAPACITY);

  pthread_exit(NULL);
}

/*
 * Function: cargo_aircraft
 * Parameters: *ai_ptr - pointer to aircraft_info structure (the cargo aircraft)
 * Returns: void* (pthreads)
 * Description: Simulates the behavior of a cargo aircraft thread 
 */
void* cargo_aircraft(void *ai_ptr) 
{
  aircraft_info *ai = (aircraft_info*)ai_ptr;
  
  /* Record arrival time for fuel tracking */
  ai->arrival_timestamp = time(NULL);

  /* Request runway access */
  cargo_enter(ai);

  printf("Cargo aircraft %d (fuel: %ds) is now on the runway (direction: %s)\n", 
         ai->aircraft_id, ai->fuel_reserve,
         current_direction == NORTH ? "NORTH" : "SOUTH");

  if (!(aircraft_on_runway <= MAX_RUNWAY_CAPACITY && aircraft_on_runway >= 0)) {
    printf("ASSERT FAILURE: aircraft_on_runway=%d (should be 0-%d)\n", aircraft_on_runway, 
            MAX_RUNWAY_CAPACITY);
    printf("Runway state: commercial=%d, cargo=%d, emergency=%d, direction=%s\n", 
           commercial_on_runway, cargo_on_runway, emergency_on_runway,
           current_direction == NORTH ? "NORTH" : "SOUTH");
  }
  assert(aircraft_on_runway <= MAX_RUNWAY_CAPACITY && aircraft_on_runway >= 0);
  assert(commercial_on_runway >= 0 && commercial_on_runway <= MAX_RUNWAY_CAPACITY);
  assert(cargo_on_runway >= 0 && cargo_on_runway <= MAX_RUNWAY_CAPACITY);
  assert(emergency_on_runway >= 0 && emergency_on_runway <= MAX_RUNWAY_CAPACITY);
  assert(commercial_on_runway == 0 ); 

  printf("Cargo aircraft %d begins runway operations for %d seconds\n", 
         ai->aircraft_id, ai->runway_time);
  use_runway(ai->runway_time);
  printf("Cargo aircraft %d completes runway operations and prepares to depart\n", 
         ai->aircraft_id);

  /* Leave runway */
  cargo_leave();        

  printf("Cargo aircraft %d has cleared the runway\n", ai->aircraft_id);

  if (!(aircraft_on_runway <= MAX_RUNWAY_CAPACITY && aircraft_on_runway >= 0)) {
    printf("ASSERT FAILURE: aircraft_on_runway=%d (should be 0-%d)\n", 
           aircraft_on_runway, MAX_RUNWAY_CAPACITY);
    printf("Runway state: commercial=%d, cargo=%d, emergency=%d, direction=%s\n", 
           commercial_on_runway, cargo_on_runway, emergency_on_runway,
           current_direction == NORTH ? "NORTH" : "SOUTH");
  }
  assert(aircraft_on_runway <= MAX_RUNWAY_CAPACITY && aircraft_on_runway >= 0);
  assert(commercial_on_runway >= 0 && commercial_on_runway <= MAX_RUNWAY_CAPACITY);
  assert(cargo_on_runway >= 0 && cargo_on_runway <= MAX_RUNWAY_CAPACITY);
  assert(emergency_on_runway >= 0 && emergency_on_runway <= MAX_RUNWAY_CAPACITY);

  pthread_exit(NULL);
}

/*
 * Function: emergency_aircraft
 * Parameters: *ai_ptr - pointer to aircraft_info structure (the emergency aircraft)
 * Returns: void* (pthreads)
 * Description: Simulates the behavior of an emergency aircraft thread 
 */
void* emergency_aircraft(void *ai_ptr) 
{
  aircraft_info *ai = (aircraft_info*)ai_ptr;
  
  /* Record arrival time for fuel and emergency timeout tracking */
  ai->arrival_timestamp = time(NULL);

  /* Request runway access */
  emergency_enter(ai);

  printf("EMERGENCY aircraft %d (fuel: %ds) is now on the runway (direction: %s)\n", 
         ai->aircraft_id, ai->fuel_reserve,
         current_direction == NORTH ? "NORTH" : "SOUTH");

  if (!(aircraft_on_runway <= MAX_RUNWAY_CAPACITY && aircraft_on_runway >= 0)) {
    printf("ASSERT FAILURE: aircraft_on_runway=%d (should be 0-%d)\n", aircraft_on_runway, 
            MAX_RUNWAY_CAPACITY);
    printf("Runway state: commercial=%d, cargo=%d, emergency=%d, direction=%s\n", 
           commercial_on_runway, cargo_on_runway, emergency_on_runway,
           current_direction == NORTH ? "NORTH" : "SOUTH");
  }
  assert(aircraft_on_runway <= MAX_RUNWAY_CAPACITY && aircraft_on_runway >= 0);
  assert(commercial_on_runway >= 0 && commercial_on_runway <= MAX_RUNWAY_CAPACITY);
  assert(cargo_on_runway >= 0 && cargo_on_runway <= MAX_RUNWAY_CAPACITY);
  assert(emergency_on_runway >= 0 && emergency_on_runway <= MAX_RUNWAY_CAPACITY);

  printf("EMERGENCY aircraft %d begins runway operations for %d seconds\n", 
         ai->aircraft_id, ai->runway_time);
  use_runway(ai->runway_time);
  printf("EMERGENCY aircraft %d completes runway operations and prepares to depart\n", 
         ai->aircraft_id);

  /* Leave runway */
  emergency_leave();        

  printf("EMERGENCY aircraft %d has cleared the runway\n", ai->aircraft_id);

  if (!(aircraft_on_runway <= MAX_RUNWAY_CAPACITY && aircraft_on_runway >= 0)) {
    printf("ASSERT FAILURE: aircraft_on_runway=%d (should be 0-%d)\n", 
           aircraft_on_runway, MAX_RUNWAY_CAPACITY);
    printf("Runway state: commercial=%d, cargo=%d, emergency=%d, direction=%s\n", 
           commercial_on_runway, cargo_on_runway, emergency_on_runway,
           current_direction == NORTH ? "NORTH" : "SOUTH");
  }
  assert(aircraft_on_runway <= MAX_RUNWAY_CAPACITY && aircraft_on_runway >= 0);
  assert(commercial_on_runway >= 0 && commercial_on_runway <= MAX_RUNWAY_CAPACITY);
  assert(cargo_on_runway >= 0 && cargo_on_runway <= MAX_RUNWAY_CAPACITY);
  assert(emergency_on_runway >= 0 && emergency_on_runway <= MAX_RUNWAY_CAPACITY);

  pthread_exit(NULL);
}

/* Main function sets up simulation and prints report at the end.
 * GUID: 355F4066-DA3E-4F74-9656-EF8097FBC985
 */
int main(int nargs, char **args) 
{
  int i;
  int result;
  int num_aircraft;
  void *status;
  pthread_t controller_tid; // thread ID for controller
  pthread_t aircraft_tid[MAX_AIRCRAFT]; // array of thread IDs for each aircraft
  aircraft_info ai[MAX_AIRCRAFT]; // array of structs holding aircraft info

  if (nargs != 2) 
  {
    printf("Usage: runway <name of inputfile>\n");
    return EINVAL;
  }

  num_aircraft = initialize(ai, args[1]); // initialize simulation
  if (num_aircraft > MAX_AIRCRAFT || num_aircraft <= 0) 
  {
    printf("Error:  Bad number of aircraft threads. "
           "Maybe there was a problem with your input file?\n");
    return 1;
  }

  printf("Starting runway simulation with %d aircraft ...\n", num_aircraft);

  // start the controller thread
  result = pthread_create(&controller_tid, NULL, controller_thread, NULL);

  if (result) 
  {
    printf("runway:  pthread_create failed for controller: %s\n", strerror(result));
    exit(1);
  }

  // create aircraft threads
  for (i = 0; i < num_aircraft; i++) 
  {
    ai[i].aircraft_id = i;
    sleep(ai[i].arrival_time);
                
    if (ai[i].aircraft_type == COMMERCIAL)
    {
      result = pthread_create(&aircraft_tid[i], NULL, commercial_aircraft, 
                             (void *)&ai[i]);
    }
    else if (ai[i].aircraft_type == CARGO)
    {
      result = pthread_create(&aircraft_tid[i], NULL, cargo_aircraft, 
                             (void *)&ai[i]);
    }
    else 
    {
      result = pthread_create(&aircraft_tid[i], NULL, emergency_aircraft, 
                             (void *)&ai[i]);
    }

    if (result) 
    {
      printf("runway: pthread_create failed for aircraft %d: %s\n", 
            i, strerror(result));
      exit(1);
    }
  }

  /* wait for all aircraft threads to finish */
  // this ensures all aircrafts complete before ending simulation
  for (i = 0; i < num_aircraft; i++) 
  {
    pthread_join(aircraft_tid[i], &status);
  }

  /* tell the controller to finish. */
  pthread_cancel(controller_tid);
  pthread_join(controller_tid, &status);

  printf("Runway simulation done.\n");

  return 0;
}

"""Everyday names, demo owners and demo number plates for simulated vehicles.

CARLA vehicles have no owners. To make the dashboard readable every vehicle gets
an INVENTED owner and plate, worked out from its id, so the same vehicle always
shows the same person during a run. Edit OWNERS to use other names. The page must
always label them as made up.
"""

OWNERS = ["Aarav", "Priya", "Rahul", "Ananya", "Vikram", "Sneha", "Arjun", "Kavya",
          "Rohan", "Meera", "Karthik", "Divya", "Imran", "Lakshmi", "Suresh", "Nisha",
          "Farhan", "Pooja", "Manoj", "Asha", "Joseph", "Swathi", "Naveen", "Ritu"]
SURNAME_INITIALS = "KSRMPVNGTB"

SERVICES = {"ambulance": "City Ambulance Service", "police": "City Police",
            "bus": "City Bus Service"}

# Names that cannot be guessed well from the simulator's own type id.
NAMES = {
    "vehicle.ford.ambulance": "Ford Ambulance",
    "vehicle.carlamotors.firetruck": "Fire Engine",
    "vehicle.carlamotors.carlacola": "Delivery Truck",
    "vehicle.carlamotors.european_hgv": "Heavy Goods Truck",
    "vehicle.mitsubishi.fusorosa": "Mitsubishi Rosa Bus",
    "vehicle.volkswagen.t2": "Volkswagen T2 Van",
    "vehicle.dodge.charger_police": "Dodge Police Car",
    "vehicle.dodge.charger": "Dodge Charger",
    "vehicle.bmw.grandtourer": "BMW Gran Tourer",
    "vehicle.audi.tt": "Audi TT",
    "vehicle.audi.etron": "Audi e-tron",
    "vehicle.lincoln.mkz": "Lincoln MKZ",
    "vehicle.tesla.cybertruck": "Tesla Cybertruck",
    "vehicle.tesla.model3": "Tesla Model 3",
    "vehicle.micro.microlino": "Microlino Mini Car",
    "vehicle.mini.cooper_s": "Mini Cooper S",
    "vehicle.mercedes.sprinter": "Mercedes Sprinter Van",
}

THINGS = {"static.sidewalk": "the kerb", "static.pole": "a pole", "static.wall": "a wall",
          "static.fence": "a fence", "static.trafficsign": "a road sign",
          "static.vegetation": "a tree or bush", "static.building": "a building",
          "static.guardrail": "a guard rail", "traffic.traffic_light": "a traffic light"}


def vehicle_name(type_id):
    """'vehicle.nissan.patrol_2021' -> 'Nissan Patrol'."""
    parts = str(type_id or "").split(".")
    if len(parts) != 3 or parts[0] != "vehicle":
        return "Unknown vehicle"
    words = [w for w in parts[2].split("_") if not (w.isdigit() and len(w) == 4)]
    base = ".".join(parts[:2] + ["_".join(words)])
    if base in NAMES:
        return NAMES[base]
    return " ".join([parts[1].title()] + [w.title() for w in words])


def thing_name(type_id):
    """Anything a vehicle can hit, in plain words."""
    text = str(type_id or "")
    if text.startswith("vehicle."):
        return vehicle_name(text)
    if text.startswith("walker."):
        return "a pedestrian"
    return THINGS.get(text, "an object beside the road")


def owner_name(actor_id, category="car", type_id=""):
    """The invented owner of a vehicle (services own their own vehicles)."""
    if "firetruck" in str(type_id):
        return "City Fire Service"
    if category in SERVICES and "volkswagen.t2" not in str(type_id):
        return SERVICES[category]
    number = int(actor_id)
    return (f"{OWNERS[number % len(OWNERS)]} "
            f"{SURNAME_INITIALS[number // len(OWNERS) % len(SURNAME_INITIALS)]}.")


def number_plate(actor_id):
    """An obviously fake plate, so it can never match a real vehicle."""
    return f"DEMO {int(actor_id):04d}"

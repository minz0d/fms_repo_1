SET LOCAL search_path TO public;

-- Keep equipment identity separate from the dispatch record and network address.
CREATE TABLE IF NOT EXISTS pinky_vehicle_identity (
    vehicle_no text PRIMARY KEY REFERENCES vehicles (vehicle_no),
    equipment_id text NOT NULL UNIQUE CHECK (equipment_id ~ '^PP_[0-9]{5}$'),
    hostname text NOT NULL UNIQUE CHECK (hostname ~ '^pinky-[a-z0-9]+$'),
    ros_domain_id integer NOT NULL UNIQUE CHECK (ros_domain_id BETWEEN 0 AND 232)
);

INSERT INTO pinky_vehicle_identity (vehicle_no, equipment_id, hostname, ros_domain_id)
SELECT v.vehicle_no, assignment.equipment_id, assignment.hostname, assignment.ros_domain_id
FROM (
    VALUES
        ('PINKY-01', 'PP_26141', 'pinky-de7b', 30),
        ('PINKY-02', 'PP_26137', 'pinky-e039', 31),
        ('PINKY-03', 'PP_26142', 'pinky-e086', 32),
        ('PINKY-04', 'PP_26135', 'pinky-e10b', 33)
) AS assignment (vehicle_no, equipment_id, hostname, ros_domain_id)
JOIN vehicles v ON v.vehicle_no = assignment.vehicle_no
ON CONFLICT (vehicle_no) DO NOTHING;

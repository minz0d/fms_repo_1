ALTER TABLE public.vehicle_commands
    ADD COLUMN params jsonb NOT NULL DEFAULT '{}'::jsonb;

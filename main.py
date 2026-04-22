from fastapi import FastAPI, HTTPException
from pydantic import BaseModel
from typing import List, Optional
import uvicorn
from flight_planner import generate_flight_path

class Point(BaseModel):
    lng: float
    lat: float

class FlightPlanRequest(BaseModel):
    polygon: List[Point]
    spacing: float
    start_point: Point
    end_point: Optional[Point] = None
    direction: Optional[str] = None

class FlightPlanResponse(BaseModel):
    path: List[Point]
    waypoints: List[Point]
    total_length: float

app = FastAPI(title="Drone Flight Planner API")

@app.post("/plan", response_model=FlightPlanResponse)
async def plan_flight(request: FlightPlanRequest):
    try:
        poly = [(p.lng, p.lat) for p in request.polygon]
        start = (request.start_point.lng, request.start_point.lat)
        end = (request.end_point.lng, request.end_point.lat) if request.end_point else None
        result = generate_flight_path(poly, request.spacing, start, request.direction, end)
        path = [Point(lng=p[0], lat=p[1]) for p in result['path']]
        waypoints = [Point(lng=p[0], lat=p[1]) for p in result['waypoints']]
        return FlightPlanResponse(path=path, waypoints=waypoints, total_length=result['total_length'])
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))

if __name__ == "__main__":
    uvicorn.run(app, host="0.0.0.0", port=8000)
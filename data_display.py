from fastapi import FastAPI, Request
from fastapi.middleware.cors import CORSMiddleware
from pydantic import BaseModel
import redis

app = FastAPI()


command = ''

app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials = True,
    allow_methods=["*"],
    allow_headers=["*"],
)

r = redis.Redis(host='localhost', port=6379, db=0)

r.delete('user_command')
r.delete('target_x')
r.delete('target_y')

class CommandRequest(BaseModel):
    command: str

@app.post("/send_coordinates")
async def send_coordinates(request: Request):
    data = await request.json()
    x = data.get("x")
    y = data.get("y")

    if x is not None and y is not None:
        r.set("target_x", x)
        r.set("target_y", y)
        return{"status": "success"}
    else:
        return {"status": "error", "message": "missing x or y"}

@app.post("/send_command")
def send_command(cmd: CommandRequest):
    global command
    print(f"Received command from frontend: {cmd.command}")

    command = cmd.command
    r.set('user_command', command)

    return {"status": "ok"}

@app.get("/data")
def get_data():
    keys = [
        'speed','turn','angle_diff',
        'free','occupied','unknown',
        'originx','originy',
        'q1','q2','q3','q4',
        'xpos', 'ypos',
        'c1x', 'c1y',
        'c2x', 'c2y',
        'c3x', 'c3y',
        'c4x', 'c4y',
        'targetCorner', 'distance',
        'targetCornerX', 'targetCornerY',
        'q1complete',
        'q2complete',
        'q3complete',
        'q4complete',
        'resolution',
        'width',
        'height'
        
    ]

    values = r.mget(keys)

    decoded = [v.decode('utf-8') if v else None for v in values]

    data = dict(zip(keys, decoded))

    return data

if __name__ == "__main__":
    import uvicorn
    uvicorn.run(app, host="0.0.0.0", port=8080)

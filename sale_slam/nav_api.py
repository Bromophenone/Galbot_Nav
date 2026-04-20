from fastapi import FastAPI, HTTPException, Query

from Galbot_Nav import GalbotNavManager

app = FastAPI(title="Galbot Navigation API", version="2.0.0")
nav_manager = GalbotNavManager()


@app.get("/")
def root():
    return {"message": "service is running"}


@app.get("/health")
def health():
    return {"status": "ok"}


@app.on_event("shutdown")
def on_shutdown():
    nav_manager.shutdown()


@app.get("/api/navigation/start")
def start_navigation(cid: int = Query(..., description="category_id")):
    try:
        data = nav_manager.start_navigation(cid)
        return {
            "success": True,
            "message": None,
            "data": data
        }
    except ValueError as e:
        raise HTTPException(status_code=404, detail=str(e))
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))


@app.get("/api/navigation/state")
def navigation_state(task: str = Query(..., description="task_id")):
    try:
        data = nav_manager.get_navigation_state(task)
        return {
            "success": True,
            "message": None,
            "data": data
        }
    except ValueError as e:
        raise HTTPException(status_code=404, detail=str(e))
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))


@app.get("/api/navigation/stop")
def stop_navigation(task: str = Query(..., description="task_id")):
    try:
        data = nav_manager.stop_navigation(task)
        return {
            "success": True,
            "message": None,
            "data": data
        }
    except ValueError as e:
        raise HTTPException(status_code=404, detail=str(e))
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))

# uvicorn move_given_point:app --host 0.0.0.0 --port 8000 --reload
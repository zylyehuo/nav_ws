all: help

help:
	@echo ""
	@echo "-- Help Menu"
	@echo ""
	@echo "   1. make build              - build docker image"
	@echo "   2. make run                - run docker container interactively"
	@echo "   3. make up                 - start container using docker-compose"
	@echo "   4. make down               - stop container using docker-compose"
	@echo "   5. make shell              - open shell in running container"
	@echo "   6. make clean              - remove docker image"
	@echo ""

build:
	@docker build --tag gnss_comm:latest -f ./Dockerfile ..

run:
	@docker run -it --rm gnss_comm:latest

up:
	@docker-compose up -d

down:
	@docker-compose down

shell:
	@docker exec -it gnss_comm_dev /bin/bash

clean:
	@docker rmi -f gnss_comm:latest
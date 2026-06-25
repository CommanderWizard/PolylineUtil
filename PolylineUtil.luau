--!strict
--[[
    CommanderWizard - 2026

	Utility designed to make working with polylines (ordered sequences of points) much simpler.
	Supports projecting world positions onto a polyline, computing distance along
	the path, sampling positions/directions at arbitrary distances, and more.
]]

local Polyline = {}

export type PolylineData = {
	Nodes: { Vector3 },
	CumulativeDistances: { number },
	TotalLength: number,
}

--- Build a PolylineData struct from an ordered array of nodes.
--- Precomputes cumulative distances for fast lookups.
function Polyline.new(nodes: { Vector3 }): PolylineData
	assert(#nodes >= 2, "Polyline requires at least 2 nodes")

	local cumulativeDistances = table.create(#nodes)
	cumulativeDistances[1] = 0

	for i = 2, #nodes do
		local segLength = (nodes[i] - nodes[i - 1]).Magnitude
		cumulativeDistances[i] = cumulativeDistances[i - 1] + segLength
	end

	return {
		Nodes = nodes,
		CumulativeDistances = cumulativeDistances,
		TotalLength = cumulativeDistances[#nodes],
	}
end

--- Project a world position onto the nearest point on the polyline.
--- Returns: closest point on the polyline, cumulative distance at that point, segment index.
function Polyline.closestPoint(polyline: PolylineData, worldPos: Vector3): (Vector3, number, number)
	local nodes = polyline.Nodes
	local cumDist = polyline.CumulativeDistances

	local bestPoint = nodes[1]
	local bestDist = math.huge
	local bestPathDist = 0
	local bestSegment = 1

	for i = 1, #nodes - 1 do
		local a = nodes[i]
		local b = nodes[i + 1]
		local ab = b - a
		local segLenSq = ab:Dot(ab)

		-- Project worldPos onto the line segment [a, b]
		local t: number
		if segLenSq < 1e-8 then
			t = 0 -- Degenerate segment (two overlapping nodes)
		else
			t = math.clamp((worldPos - a):Dot(ab) / segLenSq, 0, 1)
		end

		local closest = a + ab * t
		local dist = (worldPos - closest).Magnitude

		if dist < bestDist then
			bestDist = dist
			bestPoint = closest
			bestPathDist = cumDist[i] + (b - a).Magnitude * t
			bestSegment = i
		end
	end

	return bestPoint, bestPathDist, bestSegment
end

-- Get the next position along the path given a current world position and a distance to move.
function Polyline.getNextCFrameGivenStudSpeed(polyline: PolylineData, currentPos: Vector3, speed: number, dt: number): (CFrame, number)
	local _, pathDist = Polyline.closestPoint(polyline, currentPos)
	local nextDist = pathDist + speed * dt
	local pos = Polyline.getPositionAtDistance(polyline, nextDist)

	local cframe, progress = Polyline.getCframeAtPosition(polyline, pos)
	return cframe, progress
end

-- Get a CFrame at a world position on the polyline, oriented to face along the path direction.
function Polyline.getCframeAtPosition(polyline: PolylineData, worldPos: Vector3): (CFrame, number)
	local pos = Polyline.closestPoint(polyline, worldPos)
	local progress = Polyline.getPathProgress(polyline, worldPos)

	local dir = Polyline.getDirectionAtDistance(polyline, progress * polyline.TotalLength)
	return CFrame.new(pos, pos + dir), progress
end

-- Get the world position of a specific node index on the polyline. Clamped to endpoints.
function Polyline.getPositionAtNode(polyline: PolylineData, nodeIndex: number): Vector3
	return polyline.Nodes[math.clamp(nodeIndex, 1, #polyline.Nodes)]
end

-- Get a position offset from a world position along the path. Offset can be in studs or percent of total length.
function Polyline.getPointOffsetGivenPosition(polyline: PolylineData, worldPos: Vector3, offset: number, offsetType: ("Studs" | "Percent")?): Vector3
	local _, pathDist = Polyline.closestPoint(polyline, worldPos)

	if offsetType == "Percent" then
		offset = offset * polyline.TotalLength
	end

	local posPercent = (pathDist + offset) / polyline.TotalLength
	posPercent = math.clamp(posPercent, 0, 1)

	return Polyline.getPositionAtDistance(polyline, posPercent * polyline.TotalLength)
end

-- Get the next node on the path given a world position. Returns nil if at the end of the path.
function Polyline.getNextNodeFromPosition(polyline: PolylineData, worldPos: Vector3): Vector3?
	local _, _, segment = Polyline.closestPoint(polyline, worldPos)
	return Polyline.getNextNode(polyline, segment)
end

function Polyline.getNextNode(polyline: PolylineData, currentSegment: number): Vector3?
	if currentSegment >= #polyline.Nodes then
		return nil
	end
	return polyline.Nodes[currentSegment + 1], currentSegment + 1
end

--- Returns normalized path progress (0 to 1) for a world position.
function Polyline.getPathProgress(polyline: PolylineData, worldPos: Vector3): number
	if polyline.TotalLength < 1e-8 then
		return 0
	end
	local _, pathDist = Polyline.closestPoint(polyline, worldPos)
	return pathDist / polyline.TotalLength
end

--- Given a cumulative distance along the polyline, return the world position.
function Polyline.getPositionAtDistance(polyline: PolylineData, distance: number): Vector3
	local nodes = polyline.Nodes
	local cumDist = polyline.CumulativeDistances

	distance = math.clamp(distance, 0, polyline.TotalLength)

	-- Find the segment that contains this distance
	for i = 1, #nodes - 1 do
		if distance <= cumDist[i + 1] then
			local segStart = cumDist[i]
			local segLength = cumDist[i + 1] - segStart
			if segLength < 1e-8 then
				return nodes[i]
			end
			local t = (distance - segStart) / segLength
			return nodes[i]:Lerp(nodes[i + 1], t)
		end
	end

	return nodes[#nodes]
end

--- Given a cumulative distance along the polyline, return the forward direction (unit vector).
function Polyline.getDirectionAtDistance(polyline: PolylineData, distance: number): Vector3
	local nodes = polyline.Nodes
	local cumDist = polyline.CumulativeDistances

	distance = math.clamp(distance, 0, polyline.TotalLength)

	for i = 1, #nodes - 1 do
		if distance <= cumDist[i + 1] then
			local dir = nodes[i + 1] - nodes[i]
			if dir.Magnitude < 1e-8 then
				continue
			end
			return dir.Unit
		end
	end

	-- Fallback: direction of last segment
	local dir = nodes[#nodes] - nodes[#nodes - 1]
	if dir.Magnitude < 1e-8 then
		return Vector3.new(0, 0, 1)
	end
	return dir.Unit
end

return Polyline
